"""The headset page, adjusted from the teleop package's own.

The teleop package (0.1.5) serves a WebXR page that has two problems on a Quest:

- It only notices the controllers when the browser reports a change in input
  sources. When the controllers are already on as the session starts, that can
  fail to happen, and the page falls back to phone mode: it sends the pose of the
  headset instead of the hand, and motion needs an on-screen "Hold to Move"
  button.
- The grip button (side, middle finger) moves and the trigger toggles the
  gripper. Holding the trigger to move feels more natural to most people.
- The left controller is not read at all, and the right thumbstick is read from
  axis 0, which on a Quest is an unused touchpad axis (the stick is axes 2 and 3).

Here the left thumbstick's left/right is sent as leftStickX, for turning the
gripper, and the right stick's scale works.

This module copies the page to a folder of its own, looks for the controllers on
every frame, and can swap the two buttons. If the page has changed so that the
edits no longer fit, it says so and serves the package's page unchanged.
"""

from __future__ import annotations

import logging
import shutil
import tempfile
from pathlib import Path

log = logging.getLogger(__name__)

# WebXR "xr-standard" gamepad: button 0 is the trigger, 1 the grip.
BUTTONS = {"trigger": 0, "grip": 1}

_INDENT = " " * 28
_DETECT_OLD = _INDENT + "if (isVRDevice) {\n"
_DETECT_NEW = (_INDENT + "if (!isVRDevice) { isVRDevice = detectDeviceType(session); }\n"
               + _DETECT_OLD)
_MOVE_OLD = "if (gamepad.buttons[1] && gamepad.buttons[1].pressed) {"
_GRIP_OLD = ("if (gamepad.buttons[0] && gamepad.buttons[0].pressed "
             "&& !gamepad.buttons[0].wasPressed) {")
_GRIP_MEMO_OLD = "gamepad.buttons[0].wasPressed = gamepad.buttons[0].pressed;"
_RIGHT_OLD = "if (inputSource.gamepad && inputSource.handedness === 'right') {"
_LEFT_NEW = ("if (inputSource.gamepad && inputSource.handedness === 'left') {\n"
             "                        const ax = inputSource.gamepad.axes;\n"
             "                        this.leftStickX = ax.length > 2 ? ax[2] : (ax[0] || 0);\n"
             "                    }\n"
             "                    " + _RIGHT_OLD)
_SCALE_OLD = "const gamepadAxis = gamepad.axes[0];"
_SCALE_NEW = "const gamepadAxis = gamepad.axes.length > 2 ? gamepad.axes[2] : gamepad.axes[0];"
_STATE_OLD = "fps: fps,"
_STATE_NEW = ("fps: fps,\n" + " " * 40
              + "leftStickX: teleopJoystick.leftStickX || 0,")


def patch_page(html: str, move_button: str = "trigger") -> str:
    """The page with controller detection on every frame and move_button for motion.

    Raises ValueError if the page does not look as expected.
    """
    if move_button not in BUTTONS:
        raise ValueError(f"move_button must be one of {sorted(BUTTONS)}")
    for part in (_DETECT_OLD, _MOVE_OLD, _GRIP_OLD, _GRIP_MEMO_OLD, _RIGHT_OLD, _SCALE_OLD,
                 _STATE_OLD):
        if html.count(part) != 1:
            raise ValueError("the teleop page has changed")
    move = BUTTONS[move_button]
    grip = 1 - move
    html = html.replace(_DETECT_OLD, _DETECT_NEW)
    html = html.replace(_MOVE_OLD, f"if (gamepad.buttons[{move}] && "
                                   f"gamepad.buttons[{move}].pressed) {{")
    html = html.replace(_GRIP_OLD, f"if (gamepad.buttons[{grip}] && "
                                   f"gamepad.buttons[{grip}].pressed "
                                   f"&& !gamepad.buttons[{grip}].wasPressed) {{")
    html = html.replace(_GRIP_MEMO_OLD, f"gamepad.buttons[{grip}].wasPressed = "
                                        f"gamepad.buttons[{grip}].pressed;")
    html = html.replace(_RIGHT_OLD, _LEFT_NEW)
    html = html.replace(_SCALE_OLD, _SCALE_NEW)
    html = html.replace(_STATE_OLD, _STATE_NEW)
    return html


def make_frontend(package_dir: str | Path, move_button: str = "trigger",
                  target: Path | None = None) -> Path | None:
    """A folder with the adjusted page and the package's assets, or None to use the
    package's own page."""
    package_dir = Path(package_dir)
    try:
        html = patch_page((package_dir / "index.html").read_text(encoding="utf-8"), move_button)
    except (OSError, ValueError) as e:
        log.warning("VR page: using the teleop package's own page (%s). Controllers may "
                    "only be found after you take them out of sleep, and the grip moves.", e)
        return None
    target = target or Path(tempfile.gettempdir()) / "lerobot_gofa_vr_page"
    if target.exists():
        shutil.rmtree(target)
    shutil.copytree(package_dir / "assets", target / "assets")
    (target / "index.html").write_text(html, encoding="utf-8")
    return target
