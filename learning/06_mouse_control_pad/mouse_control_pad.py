#!/usr/bin/env python3
"""mouse_control_pad.py

Stand-alone version of the position pad used in the simulation, with no
Genesis and no hardware. It was built while the orientation side was
being developed, so position could be set by hand.

  Left-drag  : move target in X / Y
  Scroll     : move target in Z
  R          : reset target

The top view shows the reach limits as circles, cut at the current
height, so you can watch the guardrail push the target back.

    python3 mouse_control_pad.py
"""

import math
import tkinter as tk

from reach_guardrail import MAX_REACH, MIN_REACH, clamp_to_reach

BASE = (0.0, 0.0, 0.375)
START = (0.4, 0.0, 0.45)
XY_GAIN = 0.0025      # metres per pixel of drag, same as the final script
Z_STEP = 0.012        # metres per scroll notch, same as the final script
MIN_Z = 0.35          # do not go below the table top

SIZE = 360            # canvas size in pixels
SCALE = SIZE / (2 * 1.5)  # pixels per metre, view spans +/-1.5 m


class Pad:
    def __init__(self, root):
        self.target = list(START)
        self.last = None

        root.title("Reach guardrail pad")
        self.canvas = tk.Canvas(root, width=SIZE, height=SIZE, bg="#f4f4f4")
        self.canvas.pack(padx=10, pady=(10, 4))
        self.label = tk.Label(root, font=("Courier", 11), justify="left")
        self.label.pack(pady=(0, 10))

        self.canvas.bind("<Button-1>", self.on_press)
        self.canvas.bind("<B1-Motion>", self.on_drag)
        root.bind("<MouseWheel>", self.on_wheel)            # Windows / macOS
        root.bind("<Button-4>", lambda e: self.step_z(+1))  # Linux scroll up
        root.bind("<Button-5>", lambda e: self.step_z(-1))  # Linux scroll down
        root.bind("<r>", self.reset)
        self.redraw()

    # --- input -------------------------------------------------------
    def on_press(self, e):
        self.last = (e.x, e.y)

    def on_drag(self, e):
        dx, dy = e.x - self.last[0], e.y - self.last[1]
        self.last = (e.x, e.y)
        # Screen right = +X, screen up = +Y in this top view
        self.target[0] += dx * XY_GAIN
        self.target[1] -= dy * XY_GAIN
        self.apply_guardrail()

    def on_wheel(self, e):
        self.step_z(1 if e.delta > 0 else -1)

    def step_z(self, sign):
        self.target[2] = max(MIN_Z, self.target[2] + sign * Z_STEP)
        self.apply_guardrail()

    def reset(self, _e=None):
        self.target = list(START)
        self.redraw()

    def apply_guardrail(self):
        self.target = list(clamp_to_reach(self.target, BASE))
        self.redraw()

    # --- drawing -----------------------------------------------------
    def to_px(self, x, y):
        return SIZE / 2 + x * SCALE, SIZE / 2 - y * SCALE

    def ring(self, radius_3d, colour):
        # Slice of the reach sphere at the target's current height
        h = self.target[2] - BASE[2]
        if abs(h) >= radius_3d:
            return
        r = math.sqrt(radius_3d ** 2 - h ** 2) * SCALE
        cx, cy = self.to_px(BASE[0], BASE[1])
        self.canvas.create_oval(cx - r, cy - r, cx + r, cy + r, outline=colour, width=2)

    def redraw(self):
        c = self.canvas
        c.delete("all")
        self.ring(MAX_REACH, "#2e7d32")
        self.ring(MIN_REACH, "#c62828")
        bx, by = self.to_px(BASE[0], BASE[1])
        c.create_rectangle(bx - 6, by - 6, bx + 6, by + 6, fill="#555")
        tx, ty = self.to_px(self.target[0], self.target[1])
        c.create_oval(tx - 6, ty - 6, tx + 6, ty + 6, fill="#1565c0", outline="")

        r = math.dist(self.target, BASE)
        x, y, z = self.target
        self.label.config(
            text=f"target  x={x:+.3f}  y={y:+.3f}  z={z:+.3f} m\n"
            f"reach   {r:.3f} m   (limits {MIN_REACH} to {MAX_REACH})"
        )


if __name__ == "__main__":
    root = tk.Tk()
    Pad(root)
    root.mainloop()
