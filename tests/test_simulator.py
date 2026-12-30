"""Runs each of the simulator's test scripts, and passes if the script does.

To see everything one of them prints, run it directly from GameFramework/,
for example `python -m bridge.tests.recipes_test`.
"""

import subprocess
import sys
from pathlib import Path

import pytest

GAMEFRAMEWORK = Path(__file__).resolve().parent.parent / "GameFramework"

SCRIPTS = ["selftest", "recipes_test", "executor_test", "netgame_test", "llm_test"]


@pytest.mark.parametrize("script", SCRIPTS)
def test_script(script):
    # llm_test can take a minute or two when anthropic and openai are first imported.
    done = subprocess.run([sys.executable, "-m", f"bridge.tests.{script}"],
                          cwd=GAMEFRAMEWORK, capture_output=True, text=True,
                          encoding="utf-8", errors="replace", timeout=300)
    assert done.returncode == 0, done.stdout + done.stderr
