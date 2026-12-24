#!/usr/bin/env python3
"""Attach the firmware archives to a release on a self-hosted forge (the /api/v1 release API).

On github.com the release workflow publishes with action-gh-release; a self-hosted
forge runs the same workflow and lands here instead:

    publish_release_assets.py <server_url> <owner/repo> <tag> <dist dir>

with the job token in GITHUB_TOKEN. It creates the release for <tag> when there is
none (releases are regular datestamped YYYYMMDD / YYYYMMDD.N tags, never
prereleases), deletes every linorobot2-firmware-*.tar.gz this
cut did not produce (a re-cut must not keep a stale archive beside the
fresh ones -- the reason the GitHub path prunes too), and uploads each archive,
replacing one of the same name.
"""
import glob
import json
import os
import sys
import urllib.error
import urllib.request
import uuid

ASSET_PREFIX = "linorobot2-firmware-"


def call(method, url, token, body=None, content_type="application/json"):
    data = body if isinstance(body, (bytes, type(None))) else json.dumps(body).encode()
    req = urllib.request.Request(url, data=data, method=method,
                                 headers={"Authorization": "token " + token,
                                          "Content-Type": content_type,
                                          "Accept": "application/json"})
    try:
        with urllib.request.urlopen(req, timeout=600) as r:
            raw = r.read()
            return r.status, (json.loads(raw) if raw else None)
    except urllib.error.HTTPError as e:
        return e.code, e.read().decode(errors="replace")[:300]


def multipart(field, name, payload):
    boundary = uuid.uuid4().hex
    head = (f"--{boundary}\r\nContent-Disposition: form-data; name=\"{field}\"; filename=\"{name}\"\r\n"
            "Content-Type: application/gzip\r\n\r\n").encode()
    return head + payload + f"\r\n--{boundary}--\r\n".encode(), f"multipart/form-data; boundary={boundary}"


def main():
    if len(sys.argv) != 5:
        sys.exit(__doc__)
    server, repo, tag, dist = sys.argv[1:]
    token = os.environ.get("GITHUB_TOKEN") or sys.exit("GITHUB_TOKEN is not set")
    api = f"{server.rstrip('/')}/api/v1/repos/{repo}/releases"
    files = sorted(glob.glob(os.path.join(dist, ASSET_PREFIX + "*.tar.gz")))
    if not files:
        sys.exit("no firmware archives in " + dist)
    # Every release is a regular (non-prerelease) datestamped tag; a legacy rc-*
    # release re-cut under the old policy is flipped back to regular.
    pre = False

    st, rel = call("GET", f"{api}/tags/{tag}", token)
    if st == 404:
        st, rel = call("POST", api, token, {"tag_name": tag, "name": tag, "prerelease": pre,
                                            "body": f"Native (distro-independent) firmware for every board at {tag}."})
        if st not in (200, 201):
            sys.exit(f"could not create the release for {tag}: {st} {rel}")
        print(f"created release {tag} (prerelease={pre})")
    elif st != 200:
        sys.exit(f"could not read the release for {tag}: {st} {rel}")
    elif rel.get("prerelease") != pre:
        call("PATCH", f"{api}/{rel['id']}", token, {"prerelease": pre})

    fresh = {os.path.basename(f) for f in files}
    for a in rel.get("assets") or []:
        n = a["name"]
        if n.startswith(ASSET_PREFIX) and n.endswith(".tar.gz"):
            # Stale (not in this cut) or about to be replaced: either way it goes.
            st, err = call("DELETE", f"{api}/{rel['id']}/assets/{a['id']}", token)
            if st not in (200, 204):
                sys.exit(f"could not delete asset {n}: {st} {err}")
            print(("replacing " if n in fresh else "deleting stale asset ") + n)

    for f in files:
        name = os.path.basename(f)
        with open(f, "rb") as fh:
            body, ctype = multipart("attachment", name, fh.read())
        st, r = call("POST", f"{api}/{rel['id']}/assets?name={name}", token, body, ctype)
        if st not in (200, 201):
            sys.exit(f"could not upload {name}: {st} {r}")
        print(f"uploaded {name} ({os.path.getsize(f)} bytes)")
    print(f"{len(files)} archive(s) on release {tag}")


if __name__ == "__main__":
    main()
