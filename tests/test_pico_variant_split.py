"""The Pico family is four firmware variants, not two.

It was merged once: build_prebuilt built the `pico2` profile from the pico2w
env and the `pico` profile from the picow env, and fetch_prebuilt mapped
picow->pico and pico2w->pico2, so a plain Pico received the radio image and
enumerated as a Pico W. The split undoes that: each variant ships its own
profile built from its own env. The plain ones (pico, pico2) carry no
-D HAS_WIFI, so no Wi-Fi / syslog / OTA code is compiled and the board
enumerates as its own silicon; the W ones (picow, pico2w) carry it.

These tests pin the split so a future merge cannot sneak back in: the merge
mapping must stay gone, every variant must round-trip env<->profile, the
plain/W HAS_WIFI split must hold in platformio.ini, and the release + CI
matrices must carry all four variants x three distros.
"""
import os
import re
import sys

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(REPO_ROOT, "scripts"))

import build_prebuilt  # noqa: E402
import fetch_prebuilt  # noqa: E402

RP2_VARIANTS = ("pico", "picow", "pico2", "pico2w")
DISTROS = ("jazzy", "lyrical", "rolling")


def _matrix(path, key):
    text = open(os.path.join(REPO_ROOT, ".github", "workflows", path)).read()
    text = re.sub(r"#[^\n]*", "", text)
    m = re.search(rf"^\s*{key}:\s*\[(.*?)\]", text, re.M | re.S)
    assert m, f"no `{key}:` flow sequence in {path}"
    return [v.strip() for v in m.group(1).split(",") if v.strip()]


def test_the_rp2_family_is_four_boards():
    boards = sorted(b for b in build_prebuilt.BOARDS if b.startswith("pico"))
    assert boards == sorted(RP2_VARIANTS), (
        f"build_prebuilt.BOARDS has {boards}, expected the four RP2 variants "
        f"{sorted(RP2_VARIANTS)}")


def test_no_board_is_built_from_another_boards_env():
    """The merge was pico2<-pico2w and pico<-picow. Each board must build from
    its OWN env and stem, never a sibling's -- that equality is exactly what the
    merge broke."""
    for board, (stem, env, _desc) in build_prebuilt.BOARDS.items():
        assert board == stem == env, (
            f"board {board!r} builds from env {env!r} (stem {stem!r}); the Pico "
            f"family must not be merged -- each variant ships its own image")


def test_profile_for_env_never_merges_a_variant_into_another():
    assert fetch_prebuilt.profile_for_env("pico") == "pico-jazzy"
    assert fetch_prebuilt.profile_for_env("picow") == "picow-jazzy"
    assert fetch_prebuilt.profile_for_env("pico2") == "pico2-jazzy"
    assert fetch_prebuilt.profile_for_env("pico2w") == "pico2w-jazzy"
    # ...and the distro-suffixed envs keep their own variant too.
    assert fetch_prebuilt.profile_for_env("picow_lyrical") == "picow-lyrical"
    assert fetch_prebuilt.profile_for_env("pico2w_rolling") == "pico2w-rolling"


def test_every_variant_round_trips_env_to_profile_and_back():
    for board in RP2_VARIANTS:
        for distro in DISTROS:
            profile = f"{board}-{distro}"
            env = board if distro == build_prebuilt.DEFAULT_DISTRO else f"{board}_{distro}"
            assert profile in build_prebuilt.PROFILES, f"{profile} is not a shipped profile"
            assert fetch_prebuilt.profile_for_env(env) == profile, (
                f"env {env!r} maps to {fetch_prebuilt.profile_for_env(env)!r}, not {profile!r}")
            assert fetch_prebuilt.env_for_profile(profile) == env, (
                f"profile {profile!r} maps back to {fetch_prebuilt.env_for_profile(profile)!r}, "
                f"not {env!r}")


def test_the_plain_variants_ship_without_wifi_and_the_w_variants_with_it():
    """The whole point: the plain images carry no radio code, the W ones do."""
    ini = open(os.path.join(REPO_ROOT, "firmware", "platformio.ini")).read()

    def env_block(name):
        m = re.search(rf"^\[env:{re.escape(name)}\]\n(.*?)(?=^\[|\Z)", ini, re.M | re.S)
        assert m, f"no [env:{name}] in platformio.ini"
        return m.group(1)

    for plain in ("pico", "pico2"):
        assert "HAS_WIFI" not in env_block(plain), (
            f"[env:{plain}] must NOT define HAS_WIFI -- the plain board has no radio")
    for w in ("picow", "pico2w"):
        assert "HAS_WIFI" in env_block(w), (
            f"[env:{w}] must define HAS_WIFI -- the W board's radio is compiled in")


def test_release_and_ci_matrices_carry_all_four_variants():
    profiles = _matrix("release.yml", "profile")
    envs = _matrix("ci.yml", "env")
    for board in RP2_VARIANTS:
        for distro in DISTROS:
            assert f"{board}-{distro}" in profiles, (
                f"release.yml lacks {board}-{distro}; fetch_prebuilt would 404 on it")
            env = board if distro == build_prebuilt.DEFAULT_DISTRO else f"{board}_{distro}"
            assert env in envs, f"ci.yml lacks {env}; a link error would first appear at release"


def test_no_xrp_env_or_profile_was_introduced():
    """The XRP runs the pico2w image with an XRP env block; it is not its own
    profile or env."""
    ini = open(os.path.join(REPO_ROOT, "firmware", "platformio.ini")).read()
    assert not [e for e in re.findall(r"^\[env:([^\]]+)\]", ini, re.M) if "xrp" in e]
    assert not [p for p in _matrix("release.yml", "profile") if "xrp" in p]
    assert "pico2w-jazzy" in _matrix("release.yml", "profile")
    assert "pico2w-lyrical" in _matrix("release.yml", "profile")
