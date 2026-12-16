# ruff: noqa: E501  (the page's JavaScript is kept as one readable block)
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

Here both thumbsticks are sent (leftStickX/Y, rightStickX/Y), X and Y on the left
controller as leftX and leftY, and a click on the right stick steps the scale. A small panel
above the left controller shows the status the PC serves at /status (mode, motion,
gripper, why it holds), so the operator sees it in the headset.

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
             "                        this.leftStickY = ax.length > 3 ? ax[3] : (ax[1] || 0);\n"
             "                        const lb = inputSource.gamepad.buttons;\n"
             "                        this.leftX = !!(lb[4] && lb[4].pressed);\n"
             "                        this.leftY = !!(lb[5] && lb[5].pressed);\n"
             "                        this.leftGrip = !!(lb[1] && lb[1].pressed);\n"
             "                        this.leftStickClick = !!(lb[3] && lb[3].pressed);\n"
             "                        const lt = !!(lb[0] && lb[0].pressed);\n"
             "                        if (lt && !this.leftTriggerWas) { this.helpOpen = !this.helpOpen; }\n"
             "                        this.leftTriggerWas = lt;\n"
             "                    }\n"
             "                    " + _RIGHT_OLD)
_SCALE_OLD = "const gamepadAxis = gamepad.axes[0];"
# The right stick now jogs the tool, so the scale moves to a click on the stick:
# 1, 0.5, 0.25, and round again. The package's scale code below then never runs.
_SCALE_NEW = ("this.rightStickX = gamepad.axes.length > 2 ? gamepad.axes[2] : 0;\n"
              "                        this.rightStickY = gamepad.axes.length > 3 ? gamepad.axes[3] : 0;\n"
              "                        const click = !!(gamepad.buttons[3] && gamepad.buttons[3].pressed);\n"
              "                        if (click && !this.stickWas) {\n"
              "                            this.scale = this.scale > 0.75 ? 0.5 : (this.scale > 0.375 ? 0.25 : 1.0);\n"
              "                        }\n"
              "                        this.stickWas = click;\n"
              "                        const gamepadAxis = 0;")
_STATE_OLD = "fps: fps,"
_ALPHA_OLD = "alpha: false,"  # twice: the canvas and the XR layer
_FRAME_END_OLD = (" " * 28 + "session.requestAnimationFrame(onXRFrame);\n"
                  + " " * 24 + "}\n")
_FRAME_END_NEW = (" " * 28 + "drawStatusPanel(session, frame, xrReferenceSpace, gl);\n"
                  + _FRAME_END_OLD)
_FUNCS_OLD = "        let isVRDevice = false;\n"
_PANEL_JS = r"""
        // Status panel above the left controller, from the PC's /status.
        // The left trigger opens and closes a help page with every control.
        const statusPanel = { lines: ['waiting for the PC'], help: ['waiting for the PC'],
                              dirty: true, shownHelp: false };
        setInterval(() => {
            fetch('/status').then(r => r.json()).then(s => {
                statusPanel.lines = s.lines; statusPanel.help = s.help || statusPanel.help;
                statusPanel.dirty = true;
            }).catch(() => {});
        }, 250);
        function panelVec(a) { const n = Math.hypot(a[0], a[1], a[2]) || 1; return [a[0] / n, a[1] / n, a[2] / n]; }
        function panelCross(a, b) { return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]; }
        function initPanel(gl) {
            const vs = 'attribute vec2 a; attribute vec2 uv; uniform mat4 P, V, M; varying vec2 t;'
                + 'void main() { t = uv; gl_Position = P * V * M * vec4(a, 0.0, 1.0); }';
            const fs = 'precision mediump float; varying vec2 t; uniform sampler2D s;'
                + 'void main() { gl_FragColor = texture2D(s, t); }';
            const prog = gl.createProgram();
            for (const [type, src] of [[gl.VERTEX_SHADER, vs], [gl.FRAGMENT_SHADER, fs]]) {
                const sh = gl.createShader(type); gl.shaderSource(sh, src); gl.compileShader(sh);
                gl.attachShader(prog, sh);
            }
            gl.linkProgram(prog);
            const buf = gl.createBuffer();
            gl.bindBuffer(gl.ARRAY_BUFFER, buf);
            gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(
                [-0.5, -0.5, 0, 1, 0.5, -0.5, 1, 1, -0.5, 0.5, 0, 0, 0.5, 0.5, 1, 0]), gl.STATIC_DRAW);
            const tex = gl.createTexture();
            gl.bindTexture(gl.TEXTURE_2D, tex);
            for (const [k, v] of [[gl.TEXTURE_MIN_FILTER, gl.LINEAR], [gl.TEXTURE_MAG_FILTER, gl.LINEAR],
                                  [gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE], [gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE]]) {
                gl.texParameteri(gl.TEXTURE_2D, k, v);
            }
            const canvas = document.createElement('canvas');
            canvas.width = 512; canvas.height = 256;
            Object.assign(statusPanel, { prog, buf, tex, canvas });
        }
        function paintPanel(gl) {
            const help = !!(typeof teleopJoystick !== 'undefined' && teleopJoystick.helpOpen);
            const lines = help ? statusPanel.help : statusPanel.lines;
            const canvas = statusPanel.canvas;
            canvas.height = help ? 512 : 256;
            const c = canvas.getContext('2d');
            c.clearRect(0, 0, 512, canvas.height);
            c.fillStyle = 'rgba(20, 20, 24, 0.88)';
            c.fillRect(0, 0, 512, canvas.height);
            c.textBaseline = 'top';
            lines.forEach((line, i) => {
                if (help) {
                    c.fillStyle = i === 0 ? '#ffd24a' : (line.endsWith(':') ? '#8fd3ff' : '#ffffff');
                    c.font = (i === 0 ? 'bold 30px' : '21px') + ' sans-serif';
                    const y = 10 + i * 27;
                    if (line.startsWith('  ')) {  // "  key   what it does": two columns
                        const parts = line.trim().split(/\s{2,}/);
                        c.fillStyle = '#ffd24a';
                        c.fillText(parts[0], 28, y);
                        c.fillStyle = '#ffffff';
                        c.fillText(parts.slice(1).join(' '), 200, y);
                    } else {
                        c.fillText(line, 16, y);
                    }
                } else {
                    c.fillStyle = i === 0 ? '#ffd24a' : (line.startsWith('stop') ? '#ff7a6b' : '#ffffff');
                    c.font = (i === 0 ? 'bold 40px' : (i === lines.length - 1 ? '24px' : '32px')) + ' sans-serif';
                    c.fillText(line, 20, 16 + i * 56);
                }
            });
            gl.bindTexture(gl.TEXTURE_2D, statusPanel.tex);
            gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA, gl.RGBA, gl.UNSIGNED_BYTE, canvas);
            statusPanel.dirty = false;
            statusPanel.shownHelp = help;
        }
        function drawStatusPanel(session, frame, refSpace, gl) {
            const layer = session.renderState.baseLayer;
            gl.bindFramebuffer(gl.FRAMEBUFFER, layer.framebuffer);
            gl.clearColor(0, 0, 0, 0);
            gl.clear(gl.COLOR_BUFFER_BIT);
            let left = null;
            for (const src of session.inputSources) {
                if (src.handedness === 'left' && src.gripSpace) left = frame.getPose(src.gripSpace, refSpace);
            }
            const viewer = frame.getViewerPose(refSpace);
            if (!left || !viewer) return;
            if (!statusPanel.prog) initPanel(gl);
            const helpNow = !!(typeof teleopJoystick !== 'undefined' && teleopJoystick.helpOpen);
            if (statusPanel.dirty || helpNow !== statusPanel.shownHelp) paintPanel(gl);
            const p = left.transform.position, h = viewer.transform.position;
            const P = [p.x, p.y + (statusPanel.shownHelp ? 0.18 : 0.12), p.z];
            const z = panelVec([h.x - P[0], h.y - P[1], h.z - P[2]]);
            const x = panelVec(panelCross([0, 1, 0], z)), y = panelCross(z, x);
            const w = 0.24, hh = w * statusPanel.canvas.height / statusPanel.canvas.width;
            const M = new Float32Array([x[0] * w, x[1] * w, x[2] * w, 0, y[0] * hh, y[1] * hh, y[2] * hh, 0,
                                        z[0], z[1], z[2], 0, P[0], P[1], P[2], 1]);
            const prog = statusPanel.prog;
            gl.useProgram(prog);
            gl.bindBuffer(gl.ARRAY_BUFFER, statusPanel.buf);
            const a = gl.getAttribLocation(prog, 'a'), uv = gl.getAttribLocation(prog, 'uv');
            gl.enableVertexAttribArray(a); gl.vertexAttribPointer(a, 2, gl.FLOAT, false, 16, 0);
            gl.enableVertexAttribArray(uv); gl.vertexAttribPointer(uv, 2, gl.FLOAT, false, 16, 8);
            gl.activeTexture(gl.TEXTURE0); gl.bindTexture(gl.TEXTURE_2D, statusPanel.tex);
            gl.uniform1i(gl.getUniformLocation(prog, 's'), 0);
            gl.uniformMatrix4fv(gl.getUniformLocation(prog, 'M'), false, M);
            gl.enable(gl.BLEND); gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
            for (const view of viewer.views) {
                const vp = layer.getViewport(view);
                gl.viewport(vp.x, vp.y, vp.width, vp.height);
                gl.uniformMatrix4fv(gl.getUniformLocation(prog, 'P'), false, view.projectionMatrix);
                gl.uniformMatrix4fv(gl.getUniformLocation(prog, 'V'), false, view.transform.inverse.matrix);
                gl.drawArrays(gl.TRIANGLE_STRIP, 0, 4);
            }
        }
"""
_STATE_NEW = ("fps: fps,\n" + " " * 40
              + "leftStickX: teleopJoystick.leftStickX || 0, "
              + "leftX: !!teleopJoystick.leftX, leftY: !!teleopJoystick.leftY, "
              + "leftStickY: teleopJoystick.leftStickY || 0, "
              + "leftGrip: !!teleopJoystick.leftGrip, "
              + "leftStickClick: !!teleopJoystick.leftStickClick, "
              + "rightStickX: teleopJoystick.rightStickX || 0, "
              + "rightStickY: teleopJoystick.rightStickY || 0,")


def patch_page(html: str, move_button: str = "trigger") -> str:
    """The page with controller detection on every frame and move_button for motion.

    Raises ValueError if the page does not look as expected.
    """
    if move_button not in BUTTONS:
        raise ValueError(f"move_button must be one of {sorted(BUTTONS)}")
    for part in (_DETECT_OLD, _MOVE_OLD, _GRIP_OLD, _GRIP_MEMO_OLD, _RIGHT_OLD, _SCALE_OLD,
                 _STATE_OLD, _FRAME_END_OLD, _FUNCS_OLD):
        if html.count(part) != 1:
            raise ValueError("the teleop page has changed")
    if html.count(_ALPHA_OLD) != 2:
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
    # a transparent layer, so that passthrough shows around the status panel
    html = html.replace(_ALPHA_OLD, "alpha: true,")
    html = html.replace(_FRAME_END_OLD, _FRAME_END_NEW)
    html = html.replace(_FUNCS_OLD, _FUNCS_OLD + _PANEL_JS)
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
