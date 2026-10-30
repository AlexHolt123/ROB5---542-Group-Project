# ORIGIN: NEW
"""The old MotionPlayer, run through RosMotionPlayer, must send preshapes."""
import os

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from hand_ui.legacy.motion import Motion  # noqa: E402
from hand_ui.legacy_adapters import HandProxy  # noqa: E402


class FakeBridge:
    def __init__(self):
        self.sent = []

    def publish_preshape(self, positions):
        self.sent.append(dict(positions))


def test_motion_is_interpolated_and_published():
    bridge = FakeBridge()
    hand = HandProxy(bridge)
    motion = Motion("test", [(0.0, {"finger_0": 0.0}), (1.0, {"finger_0": 1.0})],
                    duration=1.0, easing="linear")
    hand.motion_player.play_motion(motion)
    for _ in range(10):
        hand.update(0.05)
    assert bridge.sent, "nothing was published"
    assert abs(bridge.sent[-1]["finger_0"] - 0.5) < 1e-6


def test_old_torques_are_ignored():
    hand = HandProxy(FakeBridge())
    hand.motion_player._apply_torque_change("finger_0", 0.4)  # must not raise
