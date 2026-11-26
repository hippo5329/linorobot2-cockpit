#!/usr/bin/env python3
"""UDP JPEG chunk bridge for companion ESP32-S3-CAM over base-controller UART.

Listens on UDP (default :8890) for framed chunks forwarded by the base controller's
cam_bridge (14-byte header + <=1024 B JPEG payload), reassembles complete frames,
optionally rotates by 0/90/180/270 deg clockwise, and publishes:
  - /camera/image_raw/compressed  (sensor_msgs/CompressedImage)
  - /camera/camera_info           (sensor_msgs/CameraInfo)
  - static TF base_link -> camera_link -> camera_optical_frame

Also serves an optional local HTTP server (--http-port 8181) with /capture, /stream,
and /status, and provides --send-cmd to relay ASCII commands (e.g. 'OTA 300') to the
base controller's UDP control port (:8891 -> UART2 -> S3-CAM).
"""

import argparse
import http.server
import json
import math
import socket
import struct
import sys
import threading
import time

HDR_FMT = "<2sBHBBIHB"
HDR_LEN = struct.calcsize(HDR_FMT)  # 14 bytes
SYNC = b"\xaa\x55"
TYPE_JPEG = 0x01
TYPE_STATUS = 0x02


def rotate_jpeg(jpeg_bytes: bytes, rotate_deg: int, quality: int = 85) -> tuple[bytes, int, int]:
    """Decode, rotate clockwise by 0/90/180/270 deg, and re-encode JPEG."""
    import cv2
    import numpy as np

    arr = np.frombuffer(jpeg_bytes, dtype=np.uint8)
    img = cv2.imdecode(arr, cv2.IMREAD_COLOR)
    if img is None:
        return b"", 0, 0
    if rotate_deg == 90:
        img = cv2.rotate(img, cv2.ROTATE_90_CLOCKWISE)
    elif rotate_deg == 180:
        img = cv2.rotate(img, cv2.ROTATE_180)
    elif rotate_deg == 270:
        img = cv2.rotate(img, cv2.ROTATE_90_COUNTERCLOCKWISE)
    h, w = img.shape[:2]
    if rotate_deg == 0:
        return jpeg_bytes, w, h
    ok, enc = cv2.imencode(".jpg", img, [int(cv2.IMWRITE_JPEG_QUALITY), int(quality)])
    if not ok:
        return b"", 0, 0
    return enc.tobytes(), w, h


def send_control_cmd(host: str, port: int, cmd: str, timeout: float = 2.0) -> str:
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.settimeout(timeout)
    try:
        s.sendto((cmd.strip() + "\n").encode(), (host, port))
        data, _ = s.recvfrom(512)
        return data.decode(errors="replace").strip()
    finally:
        s.close()


class FrameAssembler:
    """Reassembles chunked JPEG frames by frame_id."""

    def __init__(self, max_pending: int = 4):
        self.pending = {}
        self.max_pending = max_pending
        self.frames_ok = 0
        self.frames_dropped = 0
        self.last_status = {}

    def feed(self, datagram: bytes):
        if len(datagram) < HDR_LEN:
            return None
        sync, ptype, fid, cidx, ccnt, ts_ms, plen, flags = struct.unpack(HDR_FMT, datagram[:HDR_LEN])
        if sync != SYNC or len(datagram) < HDR_LEN + plen:
            return None
        payload = datagram[HDR_LEN : HDR_LEN + plen]
        if ptype == TYPE_STATUS:
            try:
                self.last_status = json.loads(payload.decode(errors="replace"))
            except Exception:
                pass
            return None
        if ptype != TYPE_JPEG or ccnt == 0 or cidx >= ccnt:
            return None

        entry = self.pending.get(fid)
        if entry is None:
            if len(self.pending) >= self.max_pending:
                oldest = min(self.pending, key=lambda k: self.pending[k]["t0"])
                del self.pending[oldest]
                self.frames_dropped += 1
            entry = {"ccnt": ccnt, "chunks": {}, "t0": time.monotonic(), "ts_ms": ts_ms, "flags": flags}
            self.pending[fid] = entry
        entry["chunks"][cidx] = payload
        if len(entry["chunks"]) == entry["ccnt"]:
            jpeg = b"".join(entry["chunks"][i] for i in range(entry["ccnt"]))
            del self.pending[fid]
            # Drop stale older frames
            stale = [k for k in list(self.pending) if ((fid - k) & 0xFFFF) < 0x8000 and k != fid]
            for k in stale:
                del self.pending[k]
                self.frames_dropped += 1
            self.frames_ok += 1
            return jpeg
        return None


def run_bridge(args):
    import rclpy
    from geometry_msgs.msg import TransformStamped
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, CompressedImage
    from tf2_ros import StaticTransformBroadcaster

    rclpy.init()
    node = Node("udp_camera_bridge")
    pub_img = node.create_publisher(CompressedImage, "camera/image_raw/compressed", qos_profile_sensor_data)
    pub_info = node.create_publisher(CameraInfo, "camera/camera_info", qos_profile_sensor_data)

    # Publish static TF: base_link -> camera_link -> camera_optical_frame
    tf_broadcaster = StaticTransformBroadcaster(node)
    now_msg = node.get_clock().now().to_msg()
    t1 = TransformStamped()
    t1.header.stamp = now_msg
    t1.header.frame_id = args.base_frame
    t1.child_frame_id = args.camera_frame
    t1.transform.translation.x = float(args.cam_x)
    t1.transform.translation.y = float(args.cam_y)
    t1.transform.translation.z = float(args.cam_z)
    t1.transform.rotation.w = 1.0

    # ROS optical frame: z forward, x right, y down (RPY = -pi/2, 0, -pi/2)
    t2 = TransformStamped()
    t2.header.stamp = now_msg
    t2.header.frame_id = args.camera_frame
    t2.child_frame_id = args.optical_frame
    t2.transform.rotation.x = -0.5
    t2.transform.rotation.y = 0.5
    t2.transform.rotation.z = -0.5
    t2.transform.rotation.w = 0.5
    tf_broadcaster.sendTransform([t1, t2])

    state = {"jpeg": b"", "w": 0, "h": 0, "seq": 0, "fps": 0.0, "kbps": 0.0, "cond": threading.Condition()}
    assembler = FrameAssembler()

    if args.http_port > 0:
        class Handler(http.server.BaseHTTPRequestHandler):
            def log_message(self, fmt, *a):
                pass

            def do_GET(self):
                if self.path == "/status":
                    body = json.dumps({
                        "frames_ok": assembler.frames_ok,
                        "frames_dropped": assembler.frames_dropped,
                        "w": state["w"],
                        "h": state["h"],
                        "fps": round(state["fps"], 2),
                        "kbps": round(state["kbps"], 1),
                        "rotate": args.rotate,
                        "s3cam": assembler.last_status,
                    }).encode()
                    self.send_response(200)
                    self.send_header("Content-Type", "application/json")
                    self.send_header("Content-Length", str(len(body)))
                    self.end_headers()
                    self.wfile.write(body)
                elif self.path == "/capture":
                    jpg = state["jpeg"]
                    if not jpg:
                        self.send_error(503, "no frame yet")
                        return
                    self.send_response(200)
                    self.send_header("Content-Type", "image/jpeg")
                    self.send_header("Content-Length", str(len(jpg)))
                    self.end_headers()
                    self.wfile.write(jpg)
                elif self.path == "/stream":
                    self.send_response(200)
                    self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                    self.end_headers()
                    last_seq = -1
                    try:
                        while True:
                            with state["cond"]:
                                state["cond"].wait_for(lambda: state["seq"] != last_seq, timeout=2.0)
                                jpg = state["jpeg"]
                                last_seq = state["seq"]
                            if not jpg:
                                continue
                            hdr = (
                                f"\r\n--frame\r\nContent-Type: image/jpeg\r\n"
                                f"Content-Length: {len(jpg)}\r\n\r\n"
                            ).encode()
                            self.wfile.write(hdr + jpg)
                    except Exception:
                        pass
                else:
                    self.send_error(404)

        srv = http.server.ThreadingHTTPServer(("0.0.0.0", args.http_port), Handler)
        threading.Thread(target=srv.serve_forever, daemon=True).start()
        node.get_logger().info(f"HTTP preview listening on :{args.http_port} (/capture, /stream, /status)")

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 262144)
    sock.bind(("0.0.0.0", args.udp_port))
    sock.settimeout(0.1)
    node.get_logger().info(
        f"Listening UDP :{args.udp_port} (rotate={args.rotate}deg, cam=({args.cam_x},{args.cam_y},{args.cam_z}))"
    )

    t_log = time.monotonic()
    f_win = 0
    b_win = 0
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.0)
            try:
                data, _ = sock.recvfrom(2048)
            except socket.timeout:
                continue
            raw_jpeg = assembler.feed(data)
            if raw_jpeg is None:
                continue
            jpg, w, h = rotate_jpeg(raw_jpeg, args.rotate)
            if not jpg:
                continue
            stamp = node.get_clock().now().to_msg()
            msg = CompressedImage()
            msg.header.stamp = stamp
            msg.header.frame_id = args.optical_frame
            msg.format = "jpeg"
            msg.data = jpg
            pub_img.publish(msg)

            info = CameraInfo()
            info.header = msg.header
            info.width = w
            info.height = h
            info.distortion_model = "plumb_bob"
            info.d = [0.0, 0.0, 0.0, 0.0, 0.0]
            # Nominal pinhole from OV3660 ~58.4 deg sensor horizontal FOV (swapped when rotated 90/270)
            f_px = (max(w, h) * 0.5) / math.tan(math.radians(args.hfov_deg) * 0.5)
            cx, cy = w * 0.5, h * 0.5
            info.k = [f_px, 0.0, cx, 0.0, f_px, cy, 0.0, 0.0, 1.0]
            info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
            info.p = [f_px, 0.0, cx, 0.0, 0.0, f_px, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
            pub_info.publish(info)

            with state["cond"]:
                state["jpeg"] = jpg
                state["w"] = w
                state["h"] = h
                state["seq"] += 1
                state["cond"].notify_all()
            f_win += 1
            b_win += len(jpg)
            now = time.monotonic()
            if now - t_log >= 10.0:
                dt = now - t_log
                state["fps"] = f_win / dt
                state["kbps"] = b_win * 8.0 / 1000.0 / dt
                node.get_logger().info(
                    f"stream {w}x{h}: {state['fps']:.1f} fps, {state['kbps']:.0f} kbit/s, "
                    f"ok={assembler.frames_ok} drop={assembler.frames_dropped}"
                )
                t_log = now
                f_win = 0
                b_win = 0
    finally:
        sock.close()
        node.destroy_node()
        rclpy.shutdown()


def main():
    ap = argparse.ArgumentParser(description="UDP JPEG camera bridge for UART-linked S3-CAM")
    ap.add_argument("--udp-port", type=int, default=8890)
    ap.add_argument("--http-port", type=int, default=8181)
    ap.add_argument("--rotate", type=int, choices=[0, 90, 180, 270], default=90)
    ap.add_argument("--hfov-deg", type=float, default=58.4)
    ap.add_argument("--base-frame", default="base_link")
    ap.add_argument("--camera-frame", default="camera_link")
    ap.add_argument("--optical-frame", default="camera_optical_frame")
    ap.add_argument("--cam-x", type=float, default=0.12)
    ap.add_argument("--cam-y", type=float, default=0.0)
    ap.add_argument("--cam-z", type=float, default=0.091)
    ap.add_argument("--ctrl-host", default="", help="Base controller IP for --send-cmd")
    ap.add_argument("--ctrl-port", type=int, default=8891)
    ap.add_argument("--send-cmd", default="", help="Send ASCII command (e.g. 'OTA 300') and exit")
    args = ap.parse_args()

    if args.send_cmd:
        if not args.ctrl_host:
            ap.error("--ctrl-host is required with --send-cmd")
        print(send_control_cmd(args.ctrl_host, args.ctrl_port, args.send_cmd))
        return
    run_bridge(args)


if __name__ == "__main__":
    main()
