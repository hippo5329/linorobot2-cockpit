"""The release matrix must build every prebuilt profile, and CI must build every one's env.

Phase 5: one distro-independent (native) profile per board -- PROFILES is
BOARDS x {"native"}, not BOARDS x three distros. A release attaches one
tarball per profile; scripts/fetch_prebuilt.py downloads by profile name
and fails hard when the asset is absent. So a profile that exists in
build_prebuilt.py but not in the release matrix is a 404 for every user,
with nothing upstream having gone red.

The CI check is one-directional: CI builds every env behind a shipped
profile, so it must be a superset of what ships, not an equal. (The
Wi-Fi-only variants of the W boards were dropped: ROS runs over USB
serial on them, Wi-Fi is kept for OTA and syslog only.)
"""
import os
import re
import sys

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(REPO_ROOT, "scripts"))


def _matrix_list(path, key):
    """The flow-sequence value of `key:` in a workflow matrix, comments stripped."""
    text = open(os.path.join(REPO_ROOT, ".github", "workflows", path)).read()
    text = re.sub(r"#[^\n]*", "", text)
    m = re.search(rf"^\s*{key}:\s*\[(.*?)\]", text, re.M | re.S)
    assert m, f"no `{key}:` flow sequence in {path}"
    return [v.strip() for v in m.group(1).split(",") if v.strip()]


def _profiles():
    import build_prebuilt
    return set(build_prebuilt.PROFILES)


def test_release_matrix_builds_exactly_the_prebuilt_profiles():
    listed = _matrix_list("release.yml", "profile")
    assert len(listed) == len(set(listed)), f"duplicate profile in the release matrix: {listed}"
    missing = _profiles() - set(listed)
    extra = set(listed) - _profiles()
    assert not missing, (
        f"build_prebuilt.py produces {sorted(missing)} but the release matrix does not build "
        f"them, so `fetch_prebuilt.py {sorted(missing)[0]}` will 404 against the release.")
    assert not extra, (
        f"the release matrix builds {sorted(extra)}, which build_prebuilt.py does not know how "
        f"to produce; that job will fail with 'unknown profile'.")


def test_ci_builds_the_pio_env_behind_every_shipped_profile():
    import build_prebuilt
    ci_envs = set(_matrix_list("ci.yml", "env"))
    for profile, (_cfg, env, _distro, _desc) in build_prebuilt.PROFILES.items():
        assert env in ci_envs, (
            f"profile {profile} ships PlatformIO env {env}, which ci.yml never builds. A link "
            f"error in it would first appear during a release rather than on the pull request.")


def test_every_board_is_in_both_matrices_once():
    """Phase 5: each board ships once, as a bare native profile -- no
    esp32-jazzy / esp32-lyrical / esp32-rolling multiplication."""
    import build_prebuilt
    for board in build_prebuilt.BOARDS:
        assert board in _matrix_list("release.yml", "profile")
        assert board in _matrix_list("ci.yml", "env")
    assert not any("-" in p for p in _matrix_list("release.yml", "profile"))
    assert not any("_" in e for e in _matrix_list("ci.yml", "env"))


def test_every_profile_is_a_bare_board_stamped_native():
    """Phase 5: `pico2`, never `pico2-jazzy` / `pico2-lyrical`.

    The native lino_xrce image links both /cmd_vel types and stamps
    FW_ROS_DISTRO=native, with the type chosen at run time from the env
    partition -- so one bare profile serves every distro, and a distro
    suffix would only re-multiply the matrix for identical bytes.
    """
    import build_prebuilt
    for profile, (_stem, _env, distro, _desc) in build_prebuilt.PROFILES.items():
        assert distro == "native", f"profile {profile!r} is stamped {distro!r}, not native"
        assert "-" not in profile, f"profile {profile!r} carries a distro suffix"


def test_an_env_resolves_to_the_profile_that_ships_it():
    """fetch_prebuilt maps every spelling -- bare env, legacy `<board>_<distro>`
    env, legacy `<board>-<distro>` profile -- to the one bare native profile."""
    import build_prebuilt
    import fetch_prebuilt
    for profile, (_stem, env, _distro, _desc) in build_prebuilt.PROFILES.items():
        assert fetch_prebuilt.profile_for_env(env) == profile, (
            f"env {env!r} maps to {fetch_prebuilt.profile_for_env(env)!r}, "
            f"but it is {profile!r} that ships it")
        assert fetch_prebuilt.env_for_profile(profile) == env, (
            f"profile {profile!r} maps back to "
            f"{fetch_prebuilt.env_for_profile(profile)!r}, not {env!r}")


def test_the_prune_step_can_reach_the_repo_and_cannot_fail_silently():
    """The stale-asset prune runs in a job with no checkout, so `gh` needs GH_REPO.

    Without it every `gh release view` in that step exits 1 with "could not
    determine what repo to use". The first version sent that to /dev/null and
    fell through to an empty asset list, which is indistinguishable from a
    release that has nothing stale on it: the step printed nothing, deleted
    nothing, and four cuts of rc-20260919 kept the pre-rename pico.tar.gz,
    pico2.tar.gz, esp32.tar.gz and esp32s3.tar.gz attached alongside the
    renamed ones.

    A prune that cannot prune is worse than none, because the release looks
    tidy. So this pins both halves: the step can name the repo, and a listing
    failure that is not "release not found" stops the job.
    """
    text = open(os.path.join(REPO_ROOT, ".github", "workflows", "release.yml")).read()
    m = re.search(r"^      - name: Drop firmware archives.*?(?=^      - )", text, re.M | re.S)
    assert m, "the prune step is gone from release.yml"
    step = m.group(0)

    assert "GH_REPO:" in step, (
        "the prune step has no GH_REPO; its job does not check the repo out, so "
        "gh cannot tell which repository to list"
    )
    assert "2>/dev/null > old.txt" not in step, (
        "the prune step is swallowing the listing error again -- a failed "
        "`gh release view` then reads as an empty release"
    )
    assert "exit 1" in step, "a listing failure must stop the job, not prune nothing"


def test_each_profile_records_its_own_env_address():
    """The manifest tells a flasher where the env block goes, per board.

    `env_partition` was keyed off `#define USE_MCU_ENV` in the header. That
    macro was removed when the env reader stopped being optional, so the key
    silently vanished from all eight manifests -- and flash_mcu.py checks for
    it before writing one. Making it unconditional then introduced the opposite
    bug: every profile got the ESP32 constant, including the RP2 ones, whose
    env lives in the last page of their own flash.
    """
    import build_prebuilt
    import mcu_env
    for profile, (_stem, env, _distro, _desc) in build_prebuilt.PROFILES.items():
        got = build_prebuilt.env_offset_for(env)
        want = f"0x{mcu_env.env_offset(env):X}"
        assert got == want, f"{profile}: manifest would say {got}, board uses {want}"
        if env.split("_")[0] in mcu_env.RP2_ENV_OFFSETS:
            assert got.startswith("0x10"), (
                f"{profile}: {got} is not an RP2 flash address -- that is the ESP32 constant")
        else:
            assert got == "0x3FF000", f"{profile}: {got}"
