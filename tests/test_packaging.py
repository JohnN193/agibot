"""Packaging checks that keep `viam module reload` working."""

import os
import shutil
import subprocess

import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def test_entrypoint_is_not_executable_in_git():
    # If run.sh (meta.json's entrypoint) is committed executable, the cloud build assumes the
    # module is already built, skips build.sh and ships nothing ("No artifact files found").
    # build.sh runs `chmod +x run.sh` before packaging, so a local build leaves the working copy
    # executable: check the mode git will commit, and fix with `git update-index --chmod=-x run.sh`.
    if shutil.which("git") is None or not os.path.isdir(os.path.join(ROOT, ".git")):
        pytest.skip("not a git checkout")
    out = subprocess.run(["git", "ls-files", "-s", "run.sh"], cwd=ROOT, capture_output=True, text=True, check=True).stdout
    assert out.split()[0] == "100644", f"run.sh must be committed as 100644, got {out.strip()}"
