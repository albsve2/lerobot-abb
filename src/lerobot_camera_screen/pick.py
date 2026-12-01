"""Pick the screen region for the screen camera by dragging a box.

    python -m lerobot_camera_screen.pick            box locked to 4:3 (640x480)
    python -m lerobot_camera_screen.pick --free     any shape

A dark see-through layer covers the screen. Drag over the area to record, release, and the region
is printed in the form lerobot-record wants. Esc cancels.
"""

from __future__ import annotations

import argparse
import sys


def make_dpi_aware() -> None:
    """Use real pixels on Windows with display scaling, like mss does."""
    if sys.platform == "win32":
        import ctypes

        try:
            ctypes.windll.shcore.SetProcessDpiAwareness(2)
        except (AttributeError, OSError):
            ctypes.windll.user32.SetProcessDPIAware()


def lock_aspect(x0: int, y0: int, x1: int, y1: int, aspect: float) -> tuple[int, int]:
    """Move the dragged corner so that the box gets width / height = aspect."""
    w, h = abs(x1 - x0), abs(y1 - y0)
    if w < h * aspect:
        w = round(h * aspect)
    else:
        h = round(w / aspect)
    return x0 + (w if x1 >= x0 else -w), y0 + (h if y1 >= y0 else -h)


def region_from_box(x0: int, y0: int, x1: int, y1: int, left: int, top: int) -> list[int]:
    """Box in window coordinates to [left, top, width, height] in screen coordinates."""
    return [left + min(x0, x1), top + min(y0, y1), abs(x1 - x0), abs(y1 - y0)]


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--free", action="store_true", help="do not lock the box to 4:3")
    parser.add_argument("--monitor", type=int, default=1)
    args = parser.parse_args()
    aspect = None if args.free else 640 / 480

    make_dpi_aware()
    import tkinter as tk

    from .screen import _make_mss

    with _make_mss() as sct:
        mon = sct.monitors[args.monitor]

    root = tk.Tk()
    root.overrideredirect(True)
    root.geometry(f"{mon['width']}x{mon['height']}+{mon['left']}+{mon['top']}")
    root.attributes("-alpha", 0.3)
    root.attributes("-topmost", True)
    canvas = tk.Canvas(root, cursor="cross", bg="black", highlightthickness=0)
    canvas.pack(fill="both", expand=True)
    canvas.create_text(mon["width"] // 2, 40, fill="white", font=("Segoe UI", 20),
                       text="Drag over the robot view. Esc cancels.")
    state: dict = {"start": None, "rect": None, "label": None, "region": None}

    def on_down(e):
        state["start"] = (e.x, e.y)

    def on_drag(e):
        x0, y0 = state["start"]
        x1, y1 = (e.x, e.y) if aspect is None else lock_aspect(x0, y0, e.x, e.y, aspect)
        for key in ("rect", "label"):
            if state[key] is not None:
                canvas.delete(state[key])
        state["rect"] = canvas.create_rectangle(x0, y0, x1, y1, outline="red", width=3)
        state["label"] = canvas.create_text(
            x1, y1 + 20, fill="white", font=("Segoe UI", 14),
            text=f"{abs(x1 - x0)} x {abs(y1 - y0)}")
        state["region"] = region_from_box(x0, y0, x1, y1, mon["left"], mon["top"])

    def on_up(e):
        root.destroy()

    canvas.bind("<ButtonPress-1>", on_down)
    canvas.bind("<B1-Motion>", on_drag)
    canvas.bind("<ButtonRelease-1>", on_up)
    root.bind("<Escape>", lambda e: (state.update(region=None), root.destroy()))
    root.mainloop()

    region = state["region"]
    if not region or region[2] < 10 or region[3] < 10:
        print("No region selected.")
        return
    left, top, width, height = region
    print(f"region: {region}")
    print("For lerobot-record:")
    print(f"  --robot.cameras=\"{{ front: {{type: screen, region: [{left}, {top}, {width}, "
          f"{height}], width: 640, height: 480, fps: 30}} }}\"")
    print("For the example:")
    print(f"  python examples/teleop_keyboard.py --screen {left},{top},{width},{height} --display")


if __name__ == "__main__":
    main()
