"""The over-the-air flash writes the env partition BEFORE the application (P0, 2026-12-21).

The TS100 stranding: a board ran firmware with its Wi-Fi credentials compiled into the
header and a BLANK env partition. flash_over_air() uploaded the app first (a prebuilt
--no-embed-secrets image, no compiled-in AP list), rebooted it, and only then wrote the
env -- so the new app booted with no credentials anywhere and stranded itself off the
network, recoverable only with a USB cable.

These tests hold flash_over_air() to the order that cannot strand: env first (the
board's own running image must accept it -- an older image that answers the env OTA
command with an error is refused BEFORE anything is written), confirmed by the
envcrc banner, and only then the app, confirmed by git AND envcrc. The fake board
below models the ArduinoOTA side: it records every upload, rejects the ones it is
told to reject, and "reboots" into whatever was written -- so the production code's
own confirm predicates are exercised against a board that behaves, not against a
stub that always says yes.
"""
import os
import struct
import sys
import time
import types

import pytest

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(REPO, "scripts"))

import flash_mcu  # noqa: E402
import mcu_env  # noqa: E402
import mcu_probe  # noqa: E402
import ota_upload  # noqa: E402
import wifi_boards  # noqa: E402

UID = "A1B2C3D4E5F6"
WANT_GIT = "deadbee"
OLD_GIT = "old1234"
WANT_CRC = 0x1234ABCD
ENV_BLOCK = struct.pack("<I", WANT_CRC) + os.urandom(4092)
NEW_IP = "192.0.2.99"


class FakeBoard:
    """The board's state as the syslog banners see it, and the OTA responder."""

    def __init__(self):
        self.git = OLD_GIT
        self.envcrc = "00000000"
        self.envota = True
        self.password = ""            # the password the RUNNING firmware answers to
        self.ip = "192.0.2.50"
        self.seen = time.time()
        self.calls = []               # every upload attempted: kind, host, password, size
        self.waits = []               # (accept predicate, state snapshot at the wait)
        self.fail_env = None          # OtaError message: the env write is refused
        self.come_back = True         # False: the board never answers after a write
        self.new_ip = None            # address the board takes after the env reboot
        self.new_ota_password = "pw-new"   # what the NEW env carries as ota_password

    def entry(self):
        return {"git": self.git, "envcrc": self.envcrc, "envota": self.envota,
                "app": "base", "distro": "jazzy", "ip": self.ip, "seen": self.seen}

    def upload(self, host, data, kind="app", port=3232, password="", timeout=10.0,
               progress=None, filename="firmware.bin"):
        self.calls.append({"kind": kind, "host": host, "password": password,
                           "size": len(data), "data": data})
        if self.password and password != self.password:
            raise ota_upload.OtaError("the board refused the OTA password")
        if kind == "env":
            if self.fail_env:
                raise ota_upload.OtaError(self.fail_env)
            # The board reboots into the new env: new envcrc, new OTA password,
            # and a new address if the env moved it to another network/lease.
            self.envcrc = f"{int.from_bytes(data[:4], 'little'):08X}"
            self.password = self.new_ota_password
            self.seen = time.time()
            if self.new_ip:
                self.ip = self.new_ip
        else:
            self.git = WANT_GIT       # the app write reboots into the new image
            self.seen = time.time()

    def wait_for(self, uid, accept, timeout, since=0.0, port=None, ping_port=None):
        snap = self.entry()
        self.waits.append((accept, snap))
        if not self.come_back:
            return {}
        return dict(snap) if accept(snap) else {}


@pytest.fixture
def board(tmp_path, monkeypatch):
    """A Wi-Fi robot on the network, every seam of flash_over_air stubbed."""
    b = FakeBoard()
    cfg = tmp_path / "ts100_config.yaml"
    cfg.write_text("robot:\n  name: ts100\nbase_controller:\n  name: esp32\n"
                   "  transport: udp4\n")
    build = tmp_path / "build"
    build.mkdir()
    (build / "firmware.bin").write_bytes(os.urandom(2048))
    env_bin = tmp_path / "env.bin"
    env_bin.write_bytes(ENV_BLOCK)

    monkeypatch.setattr(ota_upload, "upload", b.upload)
    monkeypatch.setattr(wifi_boards, "wait_for", b.wait_for)
    monkeypatch.setattr(wifi_boards, "board", lambda uid: b.entry())
    monkeypatch.setattr(wifi_boards, "heard_boards", lambda *a, **k: {})
    monkeypatch.setattr(wifi_boards, "find_robot_board", lambda *a, **k: (UID, b.entry()))
    monkeypatch.setattr(mcu_env, "env_from_config", lambda *a, **k: {
        "syslog_port": 5140, "ota_port": 3232, "ping_port": wifi_boards.PING_PORT,
        "ota_password": "pw-new"})
    monkeypatch.setattr(mcu_probe, "local_build", lambda env, prebuilt=None: {"git": WANT_GIT})
    monkeypatch.setattr(mcu_probe, "read_stamp", lambda env, port: {})
    monkeypatch.setattr(mcu_probe, "write_stamp", lambda env, port, data: True)
    monkeypatch.setattr(flash_mcu, "resolve_env_bin", lambda args, prebuilt: str(env_bin))
    b.build_dir = str(build)
    b.params = str(cfg)
    return b


def make_args(board, **over):
    a = types.SimpleNamespace(params=board.params, env="esp32s3",
                              port="/dev/ttyACM-absent", env_only=False, app_only=False,
                              ota=True, env_bin=None, app="base", sensors=None,
                              build=False, timeout=90, total_timeout=600)
    for k, v in over.items():
        setattr(a, k, v)
    return a


# ---------------------------------------------------------------- the order itself

def test_a_full_flash_writes_the_env_before_the_application(board, capsys):
    """The P0: env FIRST. A prebuilt app carries no Wi-Fi credentials, so an app
    written first reboots a board with a blank env straight off the network."""
    args = make_args(board)
    assert flash_mcu.flash_over_air(args, None, board.build_dir) == 0
    assert [c["kind"] for c in board.calls] == ["env", "app"]
    assert board.calls[0]["size"] == len(ENV_BLOCK)
    assert board.calls[1]["size"] == 2048
    out = capsys.readouterr().out
    assert "env block running" in out and f"application {WANT_GIT} running" in out


def test_the_env_is_confirmed_before_the_app_goes_and_both_are_confirmed_at_the_end(board):
    """Two confirmations, in order: the env phase waits on envcrc while the OLD app
    is still running, and the app phase's banner must carry the new git AND the env
    under it -- not the app alone."""
    args = make_args(board)
    assert flash_mcu.flash_over_air(args, None, board.build_dir) == 0
    assert len(board.waits) == 2
    accept_env, snap_env = board.waits[0]
    # The env confirmation happened while the board still ran the old application:
    # the env went first, and its reboot was verified on its own.
    assert snap_env["git"] == OLD_GIT and snap_env["envcrc"] == f"{WANT_CRC:08X}"
    assert accept_env(snap_env)
    accept_app, snap_app = board.waits[1]
    assert snap_app["git"] == WANT_GIT and snap_app["envcrc"] == f"{WANT_CRC:08X}"
    assert accept_app(snap_app)
    # The finish is git AND envcrc: a banner with the new app but a lost env is not
    # the board coming home, and neither is the old app with the new env.
    assert not accept_app({**snap_app, "envcrc": "00000000"})
    assert not accept_app({**snap_app, "git": OLD_GIT})


def test_the_application_goes_to_the_address_the_board_came_back_at(board):
    """The env reboot can move the board (a new lease, or the env named another
    network); the app write must follow it to its new address."""
    board.new_ip = NEW_IP
    args = make_args(board)
    assert flash_mcu.flash_over_air(args, None, board.build_dir) == 0
    assert board.calls[0]["host"] == "192.0.2.50"
    assert board.calls[1]["host"] == NEW_IP


# ---------------------------------------------------------------- fail-closed aborts

def test_a_refused_env_write_never_touches_the_application(board, capsys):
    """An older/upstream firmware that rejects the env OTA command: abort BEFORE the
    app, say so, and point at the one recovery that always works."""
    board.fail_env = ("the board refused the env write: 'ERR: no partition' -- its "
                      "partition table or image predates env-over-OTA; flash it once over USB")
    args = make_args(board)
    assert flash_mcu.flash_over_air(args, None, board.build_dir) == 1
    assert [c["kind"] for c in board.calls] == ["env"], "the app must never be attempted"
    out = capsys.readouterr().out
    assert "NOT touched" in out and "USB" in out


def test_a_board_that_cannot_take_an_env_is_refused_before_anything_is_written(board, capsys):
    """The banner says envota=0 (older image): no upload at all, app included."""
    board.envota = False
    args = make_args(board)
    assert flash_mcu.flash_over_air(args, None, board.build_dir) == 1
    assert board.calls == [] and board.waits == []
    out = capsys.readouterr().out
    assert "envota=1" in out and "USB" in out


def test_an_env_write_the_board_never_boots_back_stops_before_the_app(board, capsys):
    """The env went but the board did not come back (wrong Wi-Fi keys in the new
    env?): stop -- the app is not written onto a board that is not there."""
    board.come_back = False
    args = make_args(board)
    assert flash_mcu.flash_over_air(args, None, board.build_dir) == 1
    assert [c["kind"] for c in board.calls] == ["env"]
    out = capsys.readouterr().out
    assert "NOT touched" in out and "USB" in out


def test_a_missing_env_block_refuses_an_app_first_flash(board, monkeypatch, capsys):
    """No env block to write (the build failed): the app alone is refused, not
    flashed -- that is exactly the shape that stranded the TS100."""
    monkeypatch.setattr(flash_mcu, "resolve_env_bin", lambda args, prebuilt: None)
    args = make_args(board)
    assert flash_mcu.flash_over_air(args, None, board.build_dir) == 1
    assert board.calls == []
    out = capsys.readouterr().out
    assert "--env-bin" in out and "USB" in out


# ---------------------------------------------------------------- ota_password changes

def test_a_changed_ota_password_uses_the_old_one_for_env_and_the_new_one_for_app(
        board, monkeypatch):
    """The password was changed since the board's last flash: the env write
    authenticates with the password the RUNNING firmware answers to (the old one),
    the app write after the env reboot with the NEW env's password."""
    monkeypatch.setenv("LINO_OTA_PASSWORD_OLD", "pw-old")
    board.password = "pw-old"          # the running board still answers to the old one
    args = make_args(board)
    assert flash_mcu.flash_over_air(args, None, board.build_dir) == 0
    assert [(c["kind"], c["password"]) for c in board.calls] == [("env", "pw-old"),
                                                                 ("app", "pw-new")]


def test_a_board_running_another_password_is_not_stranded_by_a_failed_env(
        board, monkeypatch, capsys):
    """The config's password differs from the board's and no old password was
    given: the env write is refused, the app is NOT touched, and the message says
    how to finish (LINO_OTA_PASSWORD_OLD) or recover (USB)."""
    board.password = "pw-old"          # changed since the board's last flash
    args = make_args(board)
    assert flash_mcu.flash_over_air(args, None, board.build_dir) == 1
    assert [c["kind"] for c in board.calls] == ["env"]
    out = capsys.readouterr().out
    assert "LINO_OTA_PASSWORD_OLD" in out and "USB" in out


# ---------------------------------------------------------------- --env-only / --app-only

def test_env_only_writes_the_env_and_no_application(board, capsys):
    board.envota = True
    args = make_args(board, env_only=True)
    assert flash_mcu.flash_over_air(args, None, board.build_dir) == 0
    assert [c["kind"] for c in board.calls] == ["env"]
    assert len(board.waits) == 1
    assert board.git == OLD_GIT, "the application must not be touched"
    assert "env block running" in capsys.readouterr().out


def test_app_only_writes_the_application_and_no_env(board, capsys):
    args = make_args(board, app_only=True)
    assert flash_mcu.flash_over_air(args, None, board.build_dir) == 0
    assert [c["kind"] for c in board.calls] == ["app"]
    assert len(board.waits) == 1
    assert board.envcrc == "00000000", "the env must not be touched"
    out = capsys.readouterr().out
    assert f"application {WANT_GIT} running" in out
    assert "NOT written" in out, "--app-only warns that a blank env strands the board"


def test_env_only_and_app_only_together_are_refused(board):
    args = make_args(board, env_only=True, app_only=True)
    assert flash_mcu.flash_over_air(args, None, board.build_dir) == 1
    assert board.calls == []


def test_env_only_on_a_board_that_cannot_take_an_env_is_refused(board, capsys):
    board.envota = False
    args = make_args(board, env_only=True)
    assert flash_mcu.flash_over_air(args, None, board.build_dir) == 1
    assert board.calls == []
    assert "USB" in capsys.readouterr().out


# ---------------------------------------------------------------- the source pins the order

def test_the_env_upload_sits_before_the_application_upload_in_the_flasher():
    """A cheap regression pin on the P0: whatever the control flow, the env write
    call is above the app write call in flash_over_air()."""
    src = open(os.path.join(REPO, "scripts", "flash_mcu.py"), encoding="utf-8").read()
    i_env = src.index('ota_upload.upload(ip, block, "env"')
    i_app = src.index('ota_upload.upload(ip, open(image, "rb").read(), "app"')
    assert i_env < i_app, "the env partition must be written BEFORE the application"
