"""The adjusted headset page: controllers found on every frame, trigger to move."""

from pathlib import Path

import pytest

from lerobot_teleoperator_gofa_vr.frontend import make_frontend, patch_page

teleop = pytest.importorskip("teleop")
PAGE = Path(teleop.__file__).parent


def test_trigger_moves_and_grip_toggles_the_gripper():
    html = patch_page((PAGE / "index.html").read_text(encoding="utf-8"), "trigger")
    assert "if (gamepad.buttons[0] && gamepad.buttons[0].pressed) {" in html
    assert "gamepad.buttons[1].pressed && !gamepad.buttons[1].wasPressed" in html
    assert "if (!isVRDevice) { isVRDevice = detectDeviceType(session); }" in html


def test_grip_keeps_the_packages_buttons():
    original = (PAGE / "index.html").read_text(encoding="utf-8")
    html = patch_page(original, "grip")
    assert "if (gamepad.buttons[1] && gamepad.buttons[1].pressed) {" in html
    detect = "detectDeviceType(session)"
    assert html.count(detect) == original.count(detect) + 1


def test_frontend_folder_has_page_and_assets(tmp_path):
    folder = make_frontend(PAGE, "trigger", target=tmp_path / "page")
    assert (folder / "index.html").exists()
    assert (folder / "assets" / "teleop-ui.js").exists()


def test_a_changed_page_falls_back_to_the_packages_own(tmp_path):
    (tmp_path / "assets").mkdir()
    (tmp_path / "index.html").write_text("<html>something else</html>")
    assert make_frontend(tmp_path, "trigger", target=tmp_path / "out") is None
    with pytest.raises(ValueError):
        patch_page("<html></html>")


def test_status_route_serves_the_lines(monkeypatch):
    pytest.importorskip("httpx")
    from fastapi.testclient import TestClient

    from lerobot_teleoperator_gofa_vr import GoFaVR, GoFaVRConfig

    t = GoFaVR(GoFaVRConfig())
    monkeypatch.setattr("teleop.Teleop.run", lambda self: None)  # no real server
    t._start_server()
    client = TestClient(t._server._Teleop__app)
    status = client.get("/status").json()
    assert status["lines"][0].startswith("LINEAR")
    assert status["help"][0] == "Controls"
    page = client.get("/").text
    assert "drawStatusPanel" in page and "leftStickX" in page and "helpOpen" in page
