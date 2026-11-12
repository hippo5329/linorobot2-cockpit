"""fetch_prebuilt reads a release from github.com by default, or from the self-hosted
server named in COCKPIT_RELEASE_SERVER (same download path, /api/v1 release list)."""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "scripts"))
import fetch_prebuilt  # noqa: E402

REPO = "owner/linorobot2-cockpit"


def test_github_by_default(monkeypatch):
    monkeypatch.delenv("COCKPIT_RELEASE_SERVER", raising=False)
    assert fetch_prebuilt.asset_url("pico2-jazzy", "20261112", REPO) == (
        "https://github.com/owner/linorobot2-cockpit/releases/download/20261112/"
        "linorobot2-firmware-pico2-jazzy.tar.gz")
    assert fetch_prebuilt.releases_api_url(REPO) == (
        "https://api.github.com/repos/owner/linorobot2-cockpit/releases?per_page=20")


def test_self_hosted_server(monkeypatch):
    monkeypatch.setenv("COCKPIT_RELEASE_SERVER", "https://forge.example.net/")
    assert fetch_prebuilt.asset_url("esp32-lyrical", "rc-20261112", REPO) == (
        "https://forge.example.net/owner/linorobot2-cockpit/releases/download/rc-20261112/"
        "linorobot2-firmware-esp32-lyrical.tar.gz")
    assert fetch_prebuilt.releases_api_url(REPO) == (
        "https://forge.example.net/api/v1/repos/owner/linorobot2-cockpit/releases?limit=20")
