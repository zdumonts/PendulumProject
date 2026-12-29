"""A simple live window for the balancing cart-pole, built with Tkinter."""

from __future__ import annotations

import math
import time

try:
    import tkinter as tk
    from tkinter import font as tkfont
except ImportError as error:
    raise SystemExit(
        "Tkinter is not available for this Python. See README.md for install steps."
    ) from error

from .hardware import HardwareBuild, KIT_BUILD
from .simulation import Simulation

WIDTH = 980
HEIGHT = 600
FRAME_MS = 16

BACKGROUND = "#F2F5FA"
CARD = "#FFFFFF"
CARD_BORDER = "#E2E8F0"
CARD_SHADOW = "#DDE5F0"
TEXT = "#0F172A"
MUTED = "#64748B"
GUIDE = "#EEF2F7"
RAIL = "#CBD5E1"
RAIL_DARK = "#94A3B8"

BLUE = "#2563EB"
BLUE_HOVER = "#1D4ED8"
WHITE = "#FFFFFF"
WHEEL = "#0F172A"
WHEEL_HUB = "#94A3B8"
ROD = "#F59E0B"
BOB = "#EA580C"
BOB_HIGHLIGHT = "#FDBA74"
PIVOT = "#0F172A"

GOOD_BG = "#DCFCE7"
GOOD_TEXT = "#166534"
GOOD_DOT = "#22C55E"
BAD_BG = "#FEE2E2"
BAD_TEXT = "#B91C1C"
BAD_DOT = "#EF4444"

CARD_LEFT, CARD_TOP, CARD_RIGHT, CARD_BOTTOM = 32, 108, 948, 482
CARD_WIDTH = CARD_RIGHT - CARD_LEFT
CARD_HEIGHT = CARD_BOTTOM - CARD_TOP
RESET_BUTTON = (32, 508, 174, 556)

CART_WIDTH = 84
CART_HEIGHT = 36
WHEEL_RADIUS = 8
BOB_RADIUS = 14
MARGIN_X = 76
PIVOT_HEIGHT = 48
RAIL_BOTTOM_MARGIN = 48


class PendulumWindow:
    """Draw the simulation and handle the Reset button, keys and timer."""

    def __init__(self, root: tk.Tk, simulation: Simulation | None = None) -> None:
        self.root = root
        if simulation is None:
            self.build: HardwareBuild | None = KIT_BUILD
            self.simulation = self.build.make_simulation()
        else:
            self.build = None
            self.simulation = simulation
        self.button_hovered = False
        self.last_time = time.perf_counter()
        self.after_id: str | None = None

        root.title("Inverted Pendulum")
        root.configure(bg=BACKGROUND)
        root.resizable(False, False)

        self.canvas = tk.Canvas(
            root,
            width=WIDTH,
            height=HEIGHT,
            bg=BACKGROUND,
            highlightthickness=0,
            bd=0,
        )
        self.canvas.pack()

        family = tkfont.nametofont("TkDefaultFont").actual("family")
        self.title_font = tkfont.Font(family=family, size=-32, weight="bold")
        self.subtitle_font = tkfont.Font(family=family, size=-16)
        self.pill_font = tkfont.Font(family=family, size=-15, weight="bold")
        self.metric_font = tkfont.Font(family=family, size=-17)
        self.button_font = tkfont.Font(family=family, size=-19, weight="bold")
        self.hint_font = tkfont.Font(family=family, size=-15)
        self.limit_font = tkfont.Font(family=family, size=-12)

        self.canvas.bind("<Button-1>", self._on_click)
        self.canvas.bind("<Motion>", self._on_motion)
        self.canvas.bind("<Leave>", self._on_leave)
        root.bind("<r>", self._on_key)
        root.bind("<R>", self._on_key)
        root.bind("<Escape>", self._on_escape)
        root.bind("<Destroy>", self._on_destroy)

        self.draw()
        self._schedule_next_frame()

    def reset(self) -> None:
        """Start again with a new small tilt."""
        self.simulation.reset()
        self.last_time = time.perf_counter()
        self.draw()

    def draw(self) -> None:
        """Redraw the whole window."""
        self.canvas.delete("all")
        self._draw_header()
        self._draw_scene()
        self._draw_controls()

    def _schedule_next_frame(self) -> None:
        self.after_id = self.root.after(FRAME_MS, self._tick)

    def _tick(self) -> None:
        self.after_id = None
        now = time.perf_counter()
        elapsed = min(max(now - self.last_time, 0.0), 0.05)
        self.last_time = now
        self.simulation.advance(elapsed)
        self.draw()
        self._schedule_next_frame()

    def _on_click(self, event: tk.Event) -> None:
        if _inside(RESET_BUTTON, event.x, event.y):
            self.reset()

    def _on_motion(self, event: tk.Event) -> None:
        hovered = _inside(RESET_BUTTON, event.x, event.y)
        if hovered != self.button_hovered:
            self.button_hovered = hovered
            self.draw()

    def _on_leave(self, event: tk.Event) -> None:
        if self.button_hovered:
            self.button_hovered = False
            self.draw()

    def _on_key(self, event: tk.Event) -> None:
        self.reset()

    def _on_escape(self, event: tk.Event) -> None:
        self.root.destroy()

    def _on_destroy(self, event: tk.Event) -> None:
        # Stop the timer so no callback runs after the window is gone.
        if event.widget is self.root and self.after_id is not None:
            self.root.after_cancel(self.after_id)
            self.after_id = None

    def _subtitle_text(self) -> str:
        if self.build is None:
            return "A cart moves on a track to keep the pendulum upright."
        actuator = self.build.actuator
        return (
            f"{actuator.short_name} | {actuator.pulley_teeth}T {actuator.belt_name} | "
            f"{actuator.max_force:.0f} N limit | {actuator.max_speed:.2f} m/s max | "
            f"{round(1 / self.build.control_period):.0f} Hz loop | "
            f"{self.build.sensor_name} {self.build.sensor_bits}-bit"
        )

    def _draw_header(self) -> None:
        canvas = self.canvas
        canvas.create_text(
            36, 24, text="Inverted Pendulum", font=self.title_font, fill=TEXT, anchor="nw"
        )
        canvas.create_text(
            38,
            68,
            text=self._subtitle_text(),
            font=self.subtitle_font,
            fill=MUTED,
            anchor="nw",
        )

        if self.simulation.running:
            label = "Balancing"
            background, text_color, dot_color = GOOD_BG, GOOD_TEXT, GOOD_DOT
        else:
            label = f"{self.simulation.failure_reason} - press Reset"
            background, text_color, dot_color = BAD_BG, BAD_TEXT, BAD_DOT

        text_width = self.pill_font.measure(label)
        pill_right = CARD_RIGHT
        pill_left = pill_right - text_width - 48
        _rounded_rect(canvas, pill_left, 30, pill_right, 68, 19, fill=background)
        canvas.create_oval(
            pill_left + 16, 44, pill_left + 26, 54, fill=dot_color, outline=""
        )
        canvas.create_text(
            pill_left + 34,
            49,
            text=label,
            font=self.pill_font,
            fill=text_color,
            anchor="w",
        )

    def _draw_scene(self) -> None:
        canvas = self.canvas
        state = self.simulation.state
        physics = self.simulation.physics

        _rounded_rect(
            canvas,
            CARD_LEFT,
            CARD_TOP + 4,
            CARD_RIGHT,
            CARD_BOTTOM + 4,
            22,
            fill=CARD_SHADOW,
        )
        _rounded_rect(
            canvas,
            CARD_LEFT,
            CARD_TOP,
            CARD_RIGHT,
            CARD_BOTTOM,
            22,
            fill=CARD,
            outline=CARD_BORDER,
        )

        rail_y = CARD_TOP + CARD_HEIGHT - RAIL_BOTTOM_MARGIN
        center_x = CARD_LEFT + CARD_WIDTH / 2

        # For the selected build, draw the full 1000 mm rail. The cart still
        # stops at the firmware soft limits, which are marked on the rail.
        if self.build is None:
            rail_half_length = self.simulation.track_half_length
        else:
            rail_half_length = self.build.actuator.rail_length / 2

        # Scale so the full rail and the full rod fit inside the card.
        horizontal_scale = (CARD_WIDTH - 2 * MARGIN_X) / (2 * rail_half_length)
        vertical_space = (
            CARD_HEIGHT
            - RAIL_BOTTOM_MARGIN
            - PIVOT_HEIGHT
            - 34
            - BOB_RADIUS
        )
        scale = min(horizontal_scale, vertical_space / physics.rod_length)

        # Faint dashed guide at the center of the track.
        canvas.create_line(
            center_x,
            CARD_TOP + 26,
            center_x,
            rail_y - 26,
            fill=GUIDE,
            width=2,
            dash=(3, 7),
        )

        rail_half_px = rail_half_length * scale
        rail_left = center_x - rail_half_px
        rail_right = center_x + rail_half_px
        soft_half_px = self.simulation.track_half_length * scale
        soft_left = center_x - soft_half_px
        soft_right = center_x + soft_half_px

        # Rail and its end plates.
        canvas.create_line(
            rail_left, rail_y, rail_right, rail_y, fill=RAIL, width=8, capstyle=tk.ROUND
        )
        for end_x in (rail_left - 6, rail_right + 6):
            canvas.create_line(
                end_x,
                rail_y - 13,
                end_x,
                rail_y + 11,
                fill=RAIL_DARK,
                width=5,
                capstyle=tk.ROUND,
            )

        # Soft limits, center tick, and labels for the kit build.
        for limit_x in (soft_left, soft_right):
            canvas.create_line(
                limit_x, rail_y - 9, limit_x, rail_y + 12, fill=RAIL_DARK, width=3
            )
            if self.build is not None:
                canvas.create_text(
                    limit_x,
                    rail_y + 30,
                    text="soft limit",
                    font=self.limit_font,
                    fill=MUTED,
                    anchor="n",
                )
        canvas.create_line(
            center_x, rail_y + 12, center_x, rail_y + 18, fill=RAIL_DARK, width=2
        )

        # Cart body and wheels.
        cart_x = center_x + state.x * scale
        body_top = rail_y - PIVOT_HEIGHT
        _rounded_rect(
            canvas,
            cart_x - CART_WIDTH / 2,
            body_top,
            cart_x + CART_WIDTH / 2,
            body_top + CART_HEIGHT,
            11,
            fill=BLUE,
        )
        wheel_y = rail_y - WHEEL_RADIUS
        for offset in (-22, 22):
            wheel_x = cart_x + offset
            canvas.create_oval(
                wheel_x - WHEEL_RADIUS,
                wheel_y - WHEEL_RADIUS,
                wheel_x + WHEEL_RADIUS,
                wheel_y + WHEEL_RADIUS,
                fill=WHEEL,
                outline="",
            )
            canvas.create_oval(
                wheel_x - 3, wheel_y - 3, wheel_x + 3, wheel_y + 3, fill=WHEEL_HUB, outline=""
            )

        # Rod and bob. A positive angle leans to the right.
        pivot_x, pivot_y = cart_x, body_top
        bob_x = pivot_x + physics.rod_length * math.sin(state.angle) * scale
        bob_y = pivot_y - physics.rod_length * math.cos(state.angle) * scale
        canvas.create_line(
            pivot_x, pivot_y, bob_x, bob_y, fill=ROD, width=9, capstyle=tk.ROUND
        )
        canvas.create_oval(
            bob_x - BOB_RADIUS,
            bob_y - BOB_RADIUS,
            bob_x + BOB_RADIUS,
            bob_y + BOB_RADIUS,
            fill=BOB,
            outline="",
        )
        canvas.create_oval(
            bob_x - 8, bob_y - 8, bob_x, bob_y, fill=BOB_HIGHLIGHT, outline=""
        )
        canvas.create_oval(
            pivot_x - 6, pivot_y - 6, pivot_x + 6, pivot_y + 6, fill=PIVOT, outline=""
        )

    def _draw_controls(self) -> None:
        canvas = self.canvas
        button_left, button_top, button_right, button_bottom = RESET_BUTTON
        _rounded_rect(
            canvas,
            button_left,
            button_top,
            button_right,
            button_bottom,
            14,
            fill=BLUE_HOVER if self.button_hovered else BLUE,
        )
        canvas.create_text(
            (button_left + button_right) / 2,
            (button_top + button_bottom) / 2,
            text="Reset",
            font=self.button_font,
            fill=WHITE,
            anchor="center",
        )
        canvas.create_text(
            192, 532, text="Press R to reset", font=self.hint_font, fill=MUTED, anchor="w"
        )

        state = self.simulation.state
        max_force = getattr(self.simulation.controller, "max_force", None)
        if isinstance(max_force, (int, float)):
            force_text = f"{self.simulation.force:+.1f}/{max_force:.0f} N"
        else:
            force_text = f"{self.simulation.force:+.1f} N"
        metrics = (
            f"Tilt {math.degrees(state.angle):+5.1f}\u00b0"
            f"    Cart {state.x:+.2f} m"
            f"    Speed {state.x_velocity:+.2f} m/s"
            f"    Force {force_text}"
        )
        canvas.create_text(
            CARD_RIGHT, 532, text=metrics, font=self.metric_font, fill=MUTED, anchor="e"
        )


def _inside(rectangle: tuple[int, int, int, int], x: float, y: float) -> bool:
    left, top, right, bottom = rectangle
    return left <= x <= right and top <= y <= bottom


def _rounded_rect(
    canvas: tk.Canvas,
    x1: float,
    y1: float,
    x2: float,
    y2: float,
    radius: float,
    **options: object,
) -> int:
    """Draw a rounded rectangle as a smoothed polygon."""
    points = [
        x1 + radius, y1,
        x2 - radius, y1,
        x2, y1,
        x2, y1 + radius,
        x2, y2 - radius,
        x2, y2,
        x2 - radius, y2,
        x1 + radius, y2,
        x1, y2,
        x1, y2 - radius,
        x1, y1 + radius,
        x1, y1,
    ]
    return canvas.create_polygon(points, smooth=True, splinesteps=24, **options)


def main() -> None:
    """Open the live window."""
    try:
        root = tk.Tk()
    except tk.TclError as error:
        raise SystemExit(f"Could not open a window: {error}") from error
    PendulumWindow(root)
    root.mainloop()


if __name__ == "__main__":
    main()
