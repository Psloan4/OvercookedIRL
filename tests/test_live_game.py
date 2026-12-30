"""Plays a moment of the live game with made-up camera frames.

No cameras, screen or speakers needed. This catches crashes in main.py and the
windows; it can't tell whether tags are read well on the real table.
"""

import os
import subprocess
import sys
from pathlib import Path

os.environ["QT_QPA_PLATFORM"] = "offscreen"    # no windows on screen
os.environ["SDL_AUDIODRIVER"] = "dummy"        # no sound
GAMEFRAMEWORK = Path(__file__).resolve().parent.parent / "GameFramework"
sys.path.insert(0, str(GAMEFRAMEWORK))

import cv2
import numpy as np
import pygame
import pytest
from PySide6.QtWidgets import QApplication

import main
from ui.sound import SoundEffectPlayer

PATTY = 0       # a BURGER block in config.IDS


def table_frame():
    """A white 640x480 picture with the patty's tag on the Cooking station."""
    frame = np.full((480, 640, 3), 255, np.uint8)
    tags = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    tag = cv2.aruco.generateImageMarker(tags, PATTY, 60)
    frame[240:300, 50:110] = cv2.cvtColor(tag, cv2.COLOR_GRAY2BGR)
    return frame


class FakeFeed:
    """Stands in for FeedRelay: every camera shows the same still picture."""

    def __init__(self, url):
        self.frame = table_frame()

    def update_image(self):
        pass

    def get_frame(self):
        return self.frame


class CountingSounds(SoundEffectPlayer):
    """The real sounds, counting the points sound."""

    points_played = 0

    def play_increment_points(self):
        super().play_increment_points()
        self.points_played += 1


@pytest.fixture
def game(monkeypatch):
    app = QApplication.instance() or QApplication([])
    pygame.mixer.init()
    monkeypatch.setattr(main, "FeedRelay", FakeFeed)
    ui = main.OvercookedIRLApp(CountingSounds(), show_actions_window=True)
    yield ui
    ui.go_to_start()
    app.processEvents()


def test_a_round(game):
    game.start_game()
    assert game.state == main.STATE_PREGAME
    game._begin_round()

    for _ in range(game.SCAN_EVERY * 5):
        game._tick()
    assert game.item_handler.get_item(PATTY).state == "raw_patty"

    game.inc_points(10)
    assert game.points == 10
    assert game.sounds.points_played == 1

    game.pause()
    assert game.state == main.STATE_PAUSED
    game._resume_round()
    assert game.state == main.STATE_RUNNING

    game.end_game()
    assert game.state == main.STATE_IDLE


def test_alternate_sounds_load():
    pygame.mixer.init()
    SoundEffectPlayer(alternate_sounds=True)


def test_local_settings(tmp_path):
    """local_settings.py overrides the camera address; without it, the lab's is used."""
    show = "import config; print(config.CAMERA_HOST, config.PLAYER_CAMS['3'], config.FINAL_CAMERA_DEV)"
    for name in ("config.py", "local_settings.example.py"):
        (tmp_path / name).write_bytes((GAMEFRAMEWORK / name).read_bytes())

    def settings():
        return subprocess.run([sys.executable, "-B", "-c", show], cwd=tmp_path, check=True,
                              capture_output=True, text=True).stdout.split()

    lab = settings()
    (tmp_path / "local_settings.example.py").rename(tmp_path / "local_settings.py")
    assert settings() == lab        # the example starts out the same as the defaults
    (tmp_path / "local_settings.py").write_text('CAMERA_HOST = "1.2.3.4"\nFINAL_CAMERA_DEV = 1\n')
    assert settings() == ["1.2.3.4", "http://1.2.3.4:8080/cam/3", "1"]
