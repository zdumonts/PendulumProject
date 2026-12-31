"""A live 3D window for the balancing cart-pole, built with Tkinter."""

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
from .scene3d import Camera, CartPoleModel, Projector
from .simulation import Simulation

WIDTH = 980
HEIGHT = 700
FRAME_MS = 16

BACKGROUND = "#F2F5FA"
CARD = "#FFFFFF"
CARD_BORDER = "#E2E8F0"
CARD_SHADOW = "#DDE5F0"
TEXT = "#0F172A"
MUTED = "#64748B"
FAINT = "#94A3B8"
LEADER = "#CBD5E1"
SHADOW_OUTER = "#EEF3FA"
SHADOW_INNER = "#E3EBF5"

BLUE = "#2563EB"
BLUE_HOVER = "#1D4ED8"
WHITE = "#FFFFFF"

GOOD_BG = "#DCFCE7"
GOOD_TEXT = "#166534"
GOOD_DOT = "#22C55E"
BAD_BG = "#FEE2E2"
BAD_TEXT = "#B91C1C"
BAD_DOT = "#EF4444"

CARD_LEFT, CARD_TOP, CARD_RIGHT, CARD_BOTTOM = 32, 100, 948, 572
CARD_RECT = (CARD_LEFT, CARD_TOP, CARD_RIGHT, CARD_BOTTOM)
RESET_BUTTON = (32, 596, 174, 644)

FIT_MARGINS = (28.0, 40.0, 28.0, 40.0)
DRAG_YAW_PER_PIXEL = 0.006
DRAG_PITCH_PER_PIXEL = 0.005
MIN_PITCH = math.radians(8.0)
MAX_PITCH = math.radians(58.0)


class PendulumWindow:
    """Draw the 3D simulation and handle Reset, keys, drag and timer."""

    def __init__(self, root: tk.Tk, simulation: Simulation | None = None) -> None:
        self.root = root
        if simulation is None:
            self.build: HardwareBuild | None = KIT_BUILD
            self.simulation = self.build.make_simulation()
        else:
            self.build = None
            self.simulation = simulation
        self.button_hovered = False
        self.needs_redraw = False
        self.last_time = time.perf_counter()
        self.after_id: str | None = None
        self.model = CartPoleModel(self.build, self.simulation)
        self.camera = Camera(
            distance=self.model.camera_distance, target=self.model.camera_target
        )
        self.projector: Projector | None = None
        self.static_prepared: list[tuple[int, float, list[float], str]] | None = None
        self.face_items: list[int] = []
        self.visible_face_count = 0
        self.shadow_items: list[int] = []
        self.drag: tuple[int, int, float, float] | None = None
        self.cursor = ""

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
        self.caption_font = tkfont.Font(family=family, size=-12)
        self.callout_font = tkfont.Font(family=family, size=-12)

        self._create_background()
        self._update_projection()

        self.canvas.bind("<Button-1>", self._on_press)
        self.canvas.bind("<B1-Motion>", self._on_drag)
        self.canvas.bind("<ButtonRelease-1>", self._on_release)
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
        """Update the 3D scene, then redraw the labels and controls above it."""
        self._render_scene()
        self.canvas.delete("ui")
        self._draw_scene_labels()
        self._draw_header()
        self._draw_controls()
        self.needs_redraw = False

    def _schedule_next_frame(self) -> None:
        self.after_id = self.root.after(FRAME_MS, self._tick)

    def _tick(self) -> None:
        self.after_id = None
        start = time.perf_counter()
        elapsed = min(max(start - self.last_time, 0.0), 0.05)
        self.last_time = start
        was_running = self.simulation.running
        self.simulation.advance(elapsed)
        # Redraw live frames and any pending view/hover change. When a run has
        # stopped and the view is still, skip the full 3D redraw.
        if was_running or self.needs_redraw:
            self.draw()
        spent_ms = (time.perf_counter() - start) * 1000.0
        delay = max(1, FRAME_MS - round(spent_ms))
        self.after_id = self.root.after(delay, self._tick)

    # ------------------------------------------------------------ 3D scene
    def _create_background(self) -> None:
        canvas = self.canvas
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
        # Soft table shadows stay under the model and follow the camera.
        for _rect in self.model.shadow_rects:
            for fill in (SHADOW_OUTER, SHADOW_INNER):
                self.shadow_items.append(
                    canvas.create_polygon(
                        [0, 0, 0, 0, 0, 0, 0, 0],
                        fill=fill,
                        outline="",
                        state="hidden",
                    )
                )

    def _update_projection(self) -> None:
        self.projector = Projector(
            self.camera, CARD_RECT, self.model.fit_points, FIT_MARGINS
        )
        self.static_prepared = None
        self._update_shadow()

    def _update_shadow(self) -> None:
        if self.projector is None:
            return
        pads = (0.035, 0.008)
        index = 0
        for x0, x1, z0, z1, y in self.model.shadow_rects:
            for pad in pads:
                item = self.shadow_items[index]
                index += 1
                corners = (
                    (x0 - pad, y, z0 - pad),
                    (x1 + pad, y, z0 - pad),
                    (x1 + pad, y, z1 + pad),
                    (x0 - pad, y, z1 + pad),
                )
                coords: list[float] = []
                for corner in corners:
                    sx, sy, _ = self.projector.project(corner)
                    coords.extend((sx, sy))
                self.canvas.coords(item, *coords)
                self.canvas.itemconfigure(item, state="normal")

    def _render_scene(self) -> None:
        projector = self.projector
        if projector is None:
            return
        if self.static_prepared is None:
            static = []
            for face in self.model.static_faces:
                data = projector.face_points(face)
                if data is not None:
                    coords, depth, fill = data
                    static.append((face.layer, -depth, coords, fill))
            self.static_prepared = static
        prepared = list(self.static_prepared)
        for face in self.model.dynamic_faces(self.simulation.state):
            data = projector.face_points(face)
            if data is not None:
                coords, depth, fill = data
                prepared.append((face.layer, -depth, coords, fill))
        prepared.sort(key=lambda item: (item[0], item[1]))

        canvas = self.canvas
        previous = self.visible_face_count
        for index, (_layer, _depth, coords, fill) in enumerate(prepared):
            if index < len(self.face_items):
                item = self.face_items[index]
                canvas.coords(item, *coords)
                if index >= previous:
                    canvas.itemconfigure(
                        item, fill=fill, outline=fill, state="normal"
                    )
                else:
                    canvas.itemconfigure(item, fill=fill, outline=fill)
            else:
                item = canvas.create_polygon(
                    coords,
                    fill=fill,
                    outline=fill,
                    width=1,
                    tags="scene",
                )
                self.face_items.append(item)
        for index in range(len(prepared), previous):
            canvas.itemconfigure(self.face_items[index], state="hidden")
        self.visible_face_count = len(prepared)

    # ------------------------------------------------------------ overlays
    def _draw_scene_labels(self) -> None:
        canvas = self.canvas
        projector = self.projector
        if projector is None:
            return
        canvas.create_text(
            CARD_LEFT + 24,
            CARD_TOP + 14,
            text=self.model.caption,
            font=self.caption_font,
            fill=MUTED,
            anchor="nw",
            justify="left",
            tags="ui",
        )
        canvas.create_text(
            CARD_RIGHT - 24,
            CARD_TOP + 14,
            text="Drag to turn the view",
            font=self.caption_font,
            fill=FAINT,
            anchor="ne",
            tags="ui",
        )

        if self.build is not None and self.model.soft_limit_label_points:
            # Put both soft-limit labels in a clean row under the whole build,
            # where they stay off the model at every camera angle.
            floor_y = max(
                projector.project(point)[1]
                for point in self.model.label_floor_points
            )
            label_y = min(floor_y + 18.0, CARD_BOTTOM - 14.0)
            for point in self.model.soft_limit_label_points:
                sx, _, _ = projector.project(point)
                label_x = min(max(sx, CARD_LEFT + 42), CARD_RIGHT - 42)
                canvas.create_text(
                    label_x,
                    label_y,
                    text="soft limit",
                    font=self.limit_font,
                    fill=MUTED,
                    anchor="center",
                    tags="ui",
                )
            for text, anchor_point in self.model.callouts:
                self._draw_callout(text, anchor_point)

    def _draw_callout(self, text: str, anchor_point: tuple[float, float, float]) -> None:
        canvas = self.canvas
        projector = self.projector
        if projector is None:
            return
        ax, ay, _ = projector.project(anchor_point)
        card_mid = (CARD_LEFT + CARD_RIGHT) / 2
        chip_w = self.callout_font.measure(text) + 14.0
        chip_h = self.callout_font.metrics("linespace") + 6.0
        if ax >= card_mid:
            cx = ax + 18.0 + chip_w / 2
            cy = ay - 40.0
        else:
            cx = ax - 18.0 - chip_w / 2
            cy = ay - 38.0
        cx = min(
            max(cx, CARD_LEFT + 14.0 + chip_w / 2),
            CARD_RIGHT - 14.0 - chip_w / 2,
        )
        cy = min(
            max(cy, CARD_TOP + 54.0 + chip_h / 2),
            CARD_BOTTOM - 14.0 - chip_h / 2,
        )
        canvas.create_line(ax, ay, cx, cy, fill=LEADER, width=1, tags="ui")
        # The white chip hides the model under the text and masks the leader.
        _rounded_rect(
            canvas,
            cx - chip_w / 2,
            cy - chip_h / 2,
            cx + chip_w / 2,
            cy + chip_h / 2,
            6,
            fill=CARD,
            outline="",
            tags="ui",
        )
        canvas.create_oval(
            ax - 2, ay - 2, ax + 2, ay + 2, fill=MUTED, outline="", tags="ui"
        )
        canvas.create_text(
            cx,
            cy,
            text=text,
            font=self.callout_font,
            fill=MUTED,
            anchor="center",
            tags="ui",
        )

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
            36,
            18,
            text="Inverted Pendulum",
            font=self.title_font,
            fill=TEXT,
            anchor="nw",
            tags="ui",
        )
        canvas.create_text(
            38,
            61,
            text=self._subtitle_text(),
            font=self.subtitle_font,
            fill=MUTED,
            anchor="nw",
            tags="ui",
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
        _rounded_rect(
            canvas, pill_left, 22, pill_right, 60, 19, fill=background, tags="ui"
        )
        canvas.create_oval(
            pill_left + 16,
            36,
            pill_left + 26,
            46,
            fill=dot_color,
            outline="",
            tags="ui",
        )
        canvas.create_text(
            pill_left + 34,
            41,
            text=label,
            font=self.pill_font,
            fill=text_color,
            anchor="w",
            tags="ui",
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
            tags="ui",
        )
        canvas.create_text(
            (button_left + button_right) / 2,
            (button_top + button_bottom) / 2,
            text="Reset",
            font=self.button_font,
            fill=WHITE,
            anchor="center",
            tags="ui",
        )
        canvas.create_text(
            192,
            620,
            text="Press R to reset",
            font=self.hint_font,
            fill=MUTED,
            anchor="w",
            tags="ui",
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
            CARD_RIGHT,
            620,
            text=metrics,
            font=self.metric_font,
            fill=MUTED,
            anchor="e",
            tags="ui",
        )

    # ------------------------------------------------------------- events
    def _on_press(self, event: tk.Event) -> None:
        if _inside(RESET_BUTTON, event.x, event.y):
            self.reset()
            return
        if _inside(CARD_RECT, event.x, event.y):
            if self.button_hovered:
                self.button_hovered = False
                self.needs_redraw = True
            self.drag = (event.x, event.y, self.camera.yaw, self.camera.pitch)
            self._set_cursor("fleur")

    def _on_drag(self, event: tk.Event) -> None:
        if self.drag is None:
            return
        start_x, start_y, start_yaw, start_pitch = self.drag
        # The view moves with the pointer, as if you grab and turn the model.
        yaw = start_yaw - (event.x - start_x) * DRAG_YAW_PER_PIXEL
        pitch = start_pitch + (event.y - start_y) * DRAG_PITCH_PER_PIXEL
        pitch = min(MAX_PITCH, max(MIN_PITCH, pitch))
        if yaw == self.camera.yaw and pitch == self.camera.pitch:
            return
        self.camera = Camera(
            yaw=yaw,
            pitch=pitch,
            distance=self.camera.distance,
            target=self.camera.target,
        )
        self._update_projection()
        self.needs_redraw = True

    def _on_release(self, event: tk.Event) -> None:
        if self.drag is not None:
            self.drag = None
            self._on_motion(event)

    def _on_motion(self, event: tk.Event) -> None:
        if self.drag is not None:
            return
        hovered = _inside(RESET_BUTTON, event.x, event.y)
        if hovered != self.button_hovered:
            self.button_hovered = hovered
            self.needs_redraw = True
        if hovered:
            self._set_cursor("hand2")
        elif _inside(CARD_RECT, event.x, event.y):
            self._set_cursor("fleur")
        else:
            self._set_cursor("")

    def _on_leave(self, event: tk.Event) -> None:
        if self.button_hovered and self.drag is None:
            self.button_hovered = False
            self.needs_redraw = True
            self._set_cursor("")

    def _set_cursor(self, cursor: str) -> None:
        if cursor != self.cursor:
            self.cursor = cursor
            self.canvas.configure(cursor=cursor)

    def _on_key(self, event: tk.Event) -> None:
        self.reset()

    def _on_escape(self, event: tk.Event) -> None:
        self.root.destroy()

    def _on_destroy(self, event: tk.Event) -> None:
        # Stop the timer so no callback runs after the window is gone.
        if event.widget is self.root and self.after_id is not None:
            self.root.after_cancel(self.after_id)
            self.after_id = None


def _inside(rectangle: tuple[float, float, float, float], x: float, y: float) -> bool:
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
