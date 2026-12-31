"""A small software 3D model of the cart-pole hardware for Tkinter.

Only the standard library is used. The model is a set of flat shaded polygons
that are projected onto the Tkinter canvas and drawn back to front.

Dimensions come from HARDWARE.md and cart_pole/hardware.py. Kit parts are drawn
at their real relative sizes: plywood base, V-Slot 2040 rail, GT2 belt, motor
and 30T pulley, four V-wheels, small gantry plate, printed cart, 608ZZ pivot
bearings, AS5600, 8 x 6 mm carbon tube, and the M6 tip weight. Electronics on
the base show the ESP32, TMC2209, fuse, capacitor, DC jack, and limit switches.
The Mean Well 24 V supply sits beside the base, with power and motor leads.
"""

from __future__ import annotations

from dataclasses import dataclass
from math import cos, pi, radians, sin, sqrt
from typing import Iterable, Sequence

from .hardware import HardwareBuild, PendulumParts
from .physics import State
from .simulation import Simulation

Vec3 = tuple[float, float, float]
Color = tuple[int, int, int]

# Parts that differ from the selected kit are drawn in these colours.
WOOD_TOP: Color = (218, 189, 144)
WOOD_SIDE: Color = (184, 147, 101)
WOOD_EDGE: Color = (164, 128, 86)
ALU: Color = (196, 207, 219)
ALU_LIGHT: Color = (226, 232, 240)
ALU_DARK: Color = (116, 131, 148)
ALU_SIDE: Color = (164, 178, 194)
SLOT: Color = (94, 109, 126)
BLACK_ANODIZED: Color = (31, 42, 58)
BLACK_TOP: Color = (48, 62, 82)
BLACK_SIDE: Color = (24, 33, 47)
DELRIN: Color = (31, 36, 45)
STEEL: Color = (212, 221, 232)
STEEL_DARK: Color = (152, 164, 179)
PULLEY: Color = (205, 215, 226)
BELT: Color = (27, 35, 45)
CARBON: Color = (49, 55, 64)
PRINT_BLUE: Color = (37, 99, 235)
PRINT_BLUE_TOP: Color = (70, 130, 246)
PRINT_BLUE_SIDE: Color = (29, 78, 216)
PRINT_BLUE_DARK: Color = (30, 64, 175)
PCB_PURPLE: Color = (88, 48, 150)
PCB_NAVY: Color = (28, 52, 92)
PCB_BLACK: Color = (31, 41, 55)
GOLD: Color = (202, 163, 74)
CAP_BLACK: Color = (26, 29, 35)
WIRE_RED: Color = (220, 48, 48)
WIRE_BLACK: Color = (30, 36, 46)
WIRE_YELLOW: Color = (230, 180, 40)
WIRE_WHITE: Color = (238, 242, 247)

# Generic cart-pole colours, used when the window is given its own Simulation.
GENERIC_BASE: Color = (226, 232, 240)
GENERIC_RAIL: Color = (148, 163, 184)
GENERIC_CART: Color = (37, 99, 235)
GENERIC_ROD: Color = (245, 158, 11)
GENERIC_BOB: Color = (234, 88, 12)

LIGHT: Vec3 = (-0.32, 0.84, 0.44)
LIGHT = tuple(value / sqrt(sum(p * p for p in LIGHT)) for value in LIGHT)

AMBIENT = 0.58
DIFFUSE = 0.46

# World layout for the kit build. X runs along the rail, Y is up, Z is front.
BASE_LENGTH = 1.200
BASE_WIDTH = 0.300
BASE_THICKNESS = 0.018
RAIL_BOTTOM = 0.004
RAIL_HEIGHT = 0.020
RAIL_TOP = RAIL_BOTTOM + RAIL_HEIGHT
RAIL_WIDTH = 0.040
BELT_Y = 0.025
PIVOT_Y = 0.102
PULLEY_OFFSET = 0.020
GANTRY_TOP = 0.036
GANTRY_THICKNESS = 0.003
WHEEL_Y = 0.030
WHEEL_RADIUS = 0.0115
WHEEL_HEIGHT = 0.010
WHEEL_OFFSET_X = 0.020
WHEEL_OFFSET_Z = 0.020


def _sub(a: Vec3, b: Vec3) -> Vec3:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _dot(a: Vec3, b: Vec3) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _cross(a: Vec3, b: Vec3) -> Vec3:
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def _normalize(v: Vec3) -> Vec3:
    length = sqrt(_dot(v, v))
    if length <= 1e-12:
        return (0.0, 0.0, 1.0)
    return (v[0] / length, v[1] / length, v[2] / length)


def _centroid(points: Sequence[Vec3]) -> Vec3:
    count = len(points)
    return (
        sum(p[0] for p in points) / count,
        sum(p[1] for p in points) / count,
        sum(p[2] for p in points) / count,
    )


def _newell_normal(points: Sequence[Vec3]) -> Vec3:
    nx = ny = nz = 0.0
    count = len(points)
    for i in range(count):
        x0, y0, z0 = points[i]
        x1, y1, z1 = points[(i + 1) % count]
        nx += (y0 - y1) * (z0 + z1)
        ny += (z0 - z1) * (x0 + x1)
        nz += (x0 - x1) * (y0 + y1)
    return _normalize((nx, ny, nz))


@dataclass(frozen=True)
class Face:
    """One flat polygon with an outward normal and a paint layer."""

    points: tuple[Vec3, ...]
    normal: Vec3
    color: Color
    two_sided: bool = False
    layer: int = 1


class Mesh:
    """Build flat polygons in a local coordinate system."""

    def __init__(self, layer: int = 1) -> None:
        self.layer = layer
        self.faces: list[Face] = []

    def quad(
        self,
        p0: Vec3,
        p1: Vec3,
        p2: Vec3,
        p3: Vec3,
        color: Color,
        two_sided: bool = False,
    ) -> None:
        points = (p0, p1, p2, p3)
        self.faces.append(Face(points, _newell_normal(points), color, two_sided, self.layer))

    def polygon(
        self,
        points: Sequence[Vec3],
        color: Color,
        normal: Vec3 | None = None,
        two_sided: bool = False,
    ) -> None:
        points = tuple(points)
        if normal is None:
            normal = _newell_normal(points)
        self.faces.append(Face(points, normal, color, two_sided, self.layer))

    def oriented_polygon(
        self,
        points: Sequence[Vec3],
        color: Color,
        want_normal: Vec3,
        two_sided: bool = False,
    ) -> None:
        points = tuple(points)
        normal = _newell_normal(points)
        if _dot(normal, want_normal) < 0:
            points = tuple(reversed(points))
            normal = (-normal[0], -normal[1], -normal[2])
        self.faces.append(Face(points, normal, color, two_sided, self.layer))

    def box(
        self,
        low: Vec3,
        high: Vec3,
        color: Color,
        *,
        top: Color | None = None,
        front: Color | None = None,
        back: Color | None = None,
        sides: Color | None = None,
        split_x: int = 1,
        skip: Iterable[str] = (),
    ) -> None:
        x0, y0, z0 = low
        x1, y1, z1 = high
        top = top or color
        front = front or color
        back = back or color
        sides = sides or color
        skip = set(skip)
        cuts = [x0 + (x1 - x0) * i / split_x for i in range(split_x + 1)]
        for xa, xb in zip(cuts, cuts[1:]):
            if "top" not in skip:
                self.quad(
                    (xa, y1, z1), (xb, y1, z1), (xb, y1, z0), (xa, y1, z0), top
                )
            if "front" not in skip:
                self.quad(
                    (xa, y0, z1), (xb, y0, z1), (xb, y1, z1), (xa, y1, z1), front
                )
            if "back" not in skip:
                self.quad(
                    (xb, y0, z0), (xa, y0, z0), (xa, y1, z0), (xb, y1, z0), back
                )
        if "right" not in skip:
            self.quad(
                (x1, y0, z1), (x1, y0, z0), (x1, y1, z0), (x1, y1, z1), sides
            )
        if "left" not in skip:
            self.quad(
                (x0, y0, z0), (x0, y0, z1), (x0, y1, z1), (x0, y1, z0), sides
            )
        if "bottom" not in skip:
            self.quad(
                (x0, y0, z0), (x1, y0, z0), (x1, y0, z1), (x0, y0, z1), sides
            )

    def prism_z(
        self,
        cx: float,
        cy: float,
        cz: float,
        radius: float,
        length: float,
        sides: int,
        color: Color,
        *,
        cap_color: Color | None = None,
        start_angle: float = 0.0,
        caps: bool = True,
    ) -> None:
        z0 = cz - length / 2
        z1 = cz + length / 2
        ring = []
        for i in range(sides):
            angle = start_angle + 2 * pi * i / sides
            ring.append((cx + radius * cos(angle), cy + radius * sin(angle)))
        for i in range(sides):
            xa, ya = ring[i]
            xb, yb = ring[(i + 1) % sides]
            self.quad(
                (xa, ya, z0), (xb, yb, z0), (xb, yb, z1), (xa, ya, z1), color
            )
        if caps:
            cap_color = cap_color or color
            front_ring = [(x, y, z1) for x, y in ring]
            back_ring = [(x, y, z0) for x, y in ring]
            self.oriented_polygon(front_ring, cap_color, (0.0, 0.0, 1.0))
            self.oriented_polygon(back_ring, cap_color, (0.0, 0.0, -1.0))

    def prism_y(
        self,
        cx: float,
        cy: float,
        cz: float,
        radius: float,
        height: float,
        sides: int,
        color: Color,
        *,
        cap_color: Color | None = None,
        start_angle: float = 0.0,
        caps: bool = True,
    ) -> None:
        y0 = cy - height / 2
        y1 = cy + height / 2
        ring = []
        for i in range(sides):
            angle = start_angle + 2 * pi * i / sides
            ring.append((cx + radius * cos(angle), cz + radius * sin(angle)))
        for i in range(sides):
            xa, za = ring[i]
            xb, zb = ring[(i + 1) % sides]
            self.quad(
                (xa, y0, za), (xa, y1, za), (xb, y1, zb), (xb, y0, zb), color
            )
        if caps:
            cap_color = cap_color or color
            top_ring = [(x, y1, z) for x, z in ring]
            bottom_ring = [(x, y0, z) for x, z in ring]
            self.oriented_polygon(top_ring, cap_color, (0.0, 1.0, 0.0))
            self.oriented_polygon(bottom_ring, cap_color, (0.0, -1.0, 0.0))

    def disc_z(
        self,
        cx: float,
        cy: float,
        cz: float,
        radius: float,
        color: Color,
        *,
        sides: int = 18,
        front: bool = True,
    ) -> None:
        ring = []
        for i in range(sides):
            angle = 2 * pi * i / sides
            ring.append((cx + radius * cos(angle), cy + radius * sin(angle), cz))
        want = (0.0, 0.0, 1.0 if front else -1.0)
        self.oriented_polygon(ring, color, want)

    def disc_y(
        self,
        cx: float,
        cy: float,
        cz: float,
        radius: float,
        color: Color,
        *,
        sides: int = 18,
        top: bool = True,
    ) -> None:
        ring = []
        for i in range(sides):
            angle = 2 * pi * i / sides
            ring.append((cx + radius * cos(angle), cy, cz + radius * sin(angle)))
        want = (0.0, 1.0 if top else -1.0, 0.0)
        self.oriented_polygon(ring, color, want)

    def disc_x(
        self,
        cx: float,
        cy: float,
        cz: float,
        radius: float,
        color: Color,
        *,
        sides: int = 18,
        front: bool = True,
    ) -> None:
        ring = []
        for i in range(sides):
            angle = 2 * pi * i / sides
            ring.append((cx, cy + radius * cos(angle), cz + radius * sin(angle)))
        want = (1.0 if front else -1.0, 0.0, 0.0)
        self.oriented_polygon(ring, color, want)

    def ribbon(
        self,
        points: Sequence[tuple[float, float]],
        y: float,
        width: float,
        color: Color,
    ) -> None:
        """Draw a flat wire ribbon in the XZ plane at height y."""
        half = width / 2
        for (xa, za), (xb, zb) in zip(points, points[1:]):
            dx, dz = xb - xa, zb - za
            length = sqrt(dx * dx + dz * dz)
            if length <= 1e-12:
                continue
            nx, nz = -dz / length * half, dx / length * half
            p0 = (xa - nx, y, za - nz)
            p1 = (xb - nx, y, zb - nz)
            p2 = (xb + nx, y, zb + nz)
            p3 = (xa + nx, y, za + nz)
            self.oriented_polygon((p0, p1, p2, p3), color, (0.0, 1.0, 0.0))

    def tube(
        self,
        points: Sequence[Vec3],
        radius: float,
        sides: int,
        color: Color,
    ) -> None:
        """Draw a round cable along a 3D polyline."""
        for a, b in zip(points, points[1:]):
            axis = _normalize(_sub(b, a))
            helper = (0.0, 1.0, 0.0) if abs(axis[1]) < 0.9 else (1.0, 0.0, 0.0)
            u = _normalize(_cross(axis, helper))
            v = _normalize(_cross(axis, u))
            ring: list[Vec3] = []
            for i in range(sides):
                angle = 2 * pi * i / sides
                ring.append(
                    (
                        radius * (cos(angle) * u[0] + sin(angle) * v[0]),
                        radius * (cos(angle) * u[1] + sin(angle) * v[1]),
                        radius * (cos(angle) * u[2] + sin(angle) * v[2]),
                    )
                )
            for i in range(sides):
                r0, r1 = ring[i], ring[(i + 1) % sides]
                quad = (
                    (a[0] + r0[0], a[1] + r0[1], a[2] + r0[2]),
                    (a[0] + r1[0], a[1] + r1[1], a[2] + r1[2]),
                    (b[0] + r1[0], b[1] + r1[1], b[2] + r1[2]),
                    (b[0] + r0[0], b[1] + r0[1], b[2] + r0[2]),
                )
                outward = (r0[0] + r1[0], r0[1] + r1[1], r0[2] + r1[2])
                self.oriented_polygon(quad, color, outward)


def transform_faces(
    faces: Sequence[Face],
    *,
    translate: Vec3 = (0.0, 0.0, 0.0),
    rotate_z: float = 0.0,
    rotate_y: float = 0.0,
) -> list[Face]:
    """Move and rotate a mesh around its local origin."""
    cz, sz = cos(rotate_z), sin(rotate_z)
    cy, sy = cos(rotate_y), sin(rotate_y)
    tx, ty, tz = translate

    def turn_point(point: Vec3) -> Vec3:
        x, y, z = point
        if rotate_y:
            x, z = x * cy + z * sy, -x * sy + z * cy
        if rotate_z:
            x, y = x * cz - y * sz, x * sz + y * cz
        return (x + tx, y + ty, z + tz)

    def turn_normal(normal: Vec3) -> Vec3:
        x, y, z = normal
        if rotate_y:
            x, z = x * cy + z * sy, -x * sy + z * cy
        if rotate_z:
            x, y = x * cz - y * sz, x * sz + y * cz
        return (x, y, z)

    result = []
    for face in faces:
        result.append(
            Face(
                tuple(turn_point(p) for p in face.points),
                turn_normal(face.normal),
                face.color,
                face.two_sided,
                face.layer,
            )
        )
    return result


def shade_color(color: Color, normal: Vec3, two_sided: bool = False) -> str:
    """Turn a base colour into a shaded hex colour for one face."""
    dot = _dot(normal, LIGHT)
    if two_sided:
        dot = abs(dot)
    light = AMBIENT + DIFFUSE * max(0.0, dot)
    r = min(255, max(0, round(color[0] * light)))
    g = min(255, max(0, round(color[1] * light)))
    b = min(255, max(0, round(color[2] * light)))
    return f"#{r:02x}{g:02x}{b:02x}"


@dataclass(frozen=True)
class Camera:
    """Orbit camera around a target point."""

    yaw: float = radians(24.0)
    pitch: float = radians(22.0)
    distance: float = 2.40
    target: Vec3 = (0.0, 0.190, 0.0)

    def position(self) -> Vec3:
        horizontal = self.distance * cos(self.pitch)
        return (
            self.target[0] + horizontal * sin(self.yaw),
            self.target[1] + self.distance * sin(self.pitch),
            self.target[2] + horizontal * cos(self.yaw),
        )


class Projector:
    """Perspective projection fitted to a rectangle and a set of fit points."""

    def __init__(
        self,
        camera: Camera,
        rect: tuple[float, float, float, float],
        fit_points: Sequence[Vec3],
        margins: tuple[float, float, float, float] = (40.0, 34.0, 40.0, 42.0),
    ) -> None:
        self.position = camera.position()
        forward = _normalize(_sub(camera.target, self.position))
        world_up = (0.0, 1.0, 0.0)
        right = _normalize(_cross(forward, world_up))
        up = _cross(right, forward)
        self.forward = forward
        self.right = right
        self.up = up

        us = []
        vs = []
        for point in fit_points:
            u, v, _ = self._raw(point)
            us.append(u)
            vs.append(v)
        u_min, u_max = min(us), max(us)
        v_min, v_max = min(vs), max(vs)
        left, top, right_edge, bottom = rect
        margin_left, margin_top, margin_right, margin_bottom = margins
        width = right_edge - left - margin_left - margin_right
        height = bottom - top - margin_top - margin_bottom
        if u_max - u_min <= 1e-9:
            u_max = u_min + 1e-9
        if v_max - v_min <= 1e-9:
            v_max = v_min + 1e-9
        self.scale = min(width / (u_max - u_min), height / (v_max - v_min))
        self.center_x = (left + margin_left + right_edge - margin_right) / 2
        self.center_y = (top + margin_top + bottom - margin_bottom) / 2
        self.u_mid = (u_min + u_max) / 2
        self.v_mid = (v_min + v_max) / 2

    def _raw(self, point: Vec3) -> tuple[float, float, float]:
        dx = _sub(point, self.position)
        depth = _dot(dx, self.forward)
        if depth < 1e-6:
            depth = 1e-6
        return _dot(dx, self.right) / depth, _dot(dx, self.up) / depth, depth

    def project(self, point: Vec3) -> tuple[float, float, float]:
        """Return screen x, screen y, and depth for a world point."""
        u, v, depth = self._raw(point)
        return (
            self.center_x + (u - self.u_mid) * self.scale,
            self.center_y - (v - self.v_mid) * self.scale,
            depth,
        )

    def face_points(
        self, face: Face
    ) -> tuple[list[float], float, str] | None:
        """Return flat canvas coordinates, depth, fill. None means culled."""
        if not face.two_sided:
            centre = _centroid(face.points)
            if _dot(face.normal, _sub(self.position, centre)) <= 0.0:
                return None
        coords: list[float] = []
        depths = []
        for point in face.points:
            x, y, depth = self.project(point)
            coords.extend((x, y))
            depths.append(depth)
        return coords, sum(depths) / len(depths), shade_color(
            face.color, face.normal, face.two_sided
        )


class CartPoleModel:
    """Static and moving 3D parts for the window's build."""

    def __init__(
        self,
        build: HardwareBuild | None,
        simulation: Simulation,
    ) -> None:
        self.build = build
        self.simulation = simulation
        self.physics = simulation.physics
        self.static_faces: list[Face] = []
        self.cart_faces: list[Face] = []
        self.fit_points: list[Vec3] = []
        self.callouts: list[tuple[str, Vec3]] = []
        self.soft_limit_label_points: list[Vec3] = []
        self.base_footprint: list[Vec3] = []
        self.label_floor_points: list[Vec3] = []
        self.caption = ""
        self.shadow_rects: list[tuple[float, float, float, float, float]] = []
        self.camera_target: Vec3 = (0.0, 0.19, 0.0)
        self.camera_distance = 2.40
        self._rail_half = 0.5
        self._base_length = BASE_LENGTH
        self._pulley_mesh: Mesh | None = None
        self._idler_mesh: Mesh | None = None
        self._wheel_mesh: Mesh | None = None
        self._generic_wheel_mesh: Mesh | None = None
        self._pendulum_mesh: Mesh | None = None
        self._pulley_x = 0.0
        self._pitch_radius = 0.0
        if build is None:
            self._build_generic()
        else:
            self._build_kit(build)
        self._update_camera_bounds()

    def _update_camera_bounds(self) -> None:
        """Centre the camera on the fitted scene and back it off to suit."""
        if not self.fit_points:
            return
        xs = [p[0] for p in self.fit_points]
        ys = [p[1] for p in self.fit_points]
        zs = [p[2] for p in self.fit_points]
        min_x, max_x = min(xs), max(xs)
        min_y, max_y = min(ys), max(ys)
        min_z, max_z = min(zs), max(zs)
        self.camera_target = (
            (min_x + max_x) / 2,
            (min_y + max_y) / 2,
            (min_z + max_z) / 2,
        )
        diagonal = sqrt(
            (max_x - min_x) ** 2 + (max_y - min_y) ** 2 + (max_z - min_z) ** 2
        )
        self.camera_distance = max(2.0, 3.2 * diagonal / 2)

    # ------------------------------------------------------------------ kit
    def _build_kit(self, build: HardwareBuild) -> None:
        actuator = build.actuator
        pendulum = build.pendulum
        rail_length = actuator.rail_length
        self._rail_half = rail_length / 2
        self._base_length = max(BASE_LENGTH, rail_length + 0.20)
        self._pulley_x = self._rail_half + PULLEY_OFFSET
        self._pitch_radius = (
            actuator.pulley_teeth * actuator.belt_pitch / (2 * pi)
        )
        self._build_base()
        self._build_rail(rail_length)
        self._build_belt()
        self._build_end_mounts()
        self._build_motor()
        self._build_electronics()
        self._build_wiring()
        self._build_soft_limit_marks(simulation_track=self.simulation.track_half_length)
        self._build_cart_meshes()
        self._build_pendulum_mesh(pendulum)
        self._make_pulley_mesh()
        self._make_idler_mesh()
        self._make_wheel_mesh()
        self._make_fit_points(pendulum)
        rail_mm = rail_length * 1000
        rod_label = pendulum.rod_name.replace("carbon fiber tube", "carbon tube")
        self.caption = (
            f"Kit build: {rail_mm:.0f} mm V-Slot 2040 rail · {actuator.belt_name} belt · "
            f"NEMA 17 + {actuator.pulley_teeth}T {actuator.belt_name} pulley\n"
            f"{build.sensor_name} pivot · {rod_label} · M6 tip weight · "
            "ESP32 + TMC2209 · 24 V supply"
        )
        self.callouts = [
            (
                f"NEMA 17 motor + {actuator.pulley_teeth}T {actuator.belt_name} pulley",
                (self._pulley_x + 0.006, BELT_Y + 0.022, -0.050),
            ),
            (
                f"{rail_mm:.0f} mm V-Slot 2040 rail",
                (-self._rail_half + 0.095, RAIL_TOP + 0.003, 0.018),
            ),
        ]

    def _build_base(self) -> None:
        mesh = Mesh(layer=0)
        half_l = self._base_length / 2
        half_w = BASE_WIDTH / 2
        mesh.box(
            (-half_l, -BASE_THICKNESS, -half_w),
            (half_l, 0.0, half_w),
            WOOD_SIDE,
            front=WOOD_SIDE,
            back=WOOD_SIDE,
            sides=WOOD_EDGE,
            skip=("top", "bottom"),
        )
        # Subtle plywood bands across the top. The top stays on layer 0 so it
        # always draws under the parts that sit on the board.
        tones = (
            WOOD_TOP,
            (213, 183, 137),
            (221, 192, 148),
            (216, 186, 141),
            (222, 194, 151),
        )
        x_cuts = [-half_l + self._base_length * i / 6 for i in range(7)]
        z_cuts = [-half_w + BASE_WIDTH * i / 5 for i in range(6)]
        for xi, (xa, xb) in enumerate(zip(x_cuts, x_cuts[1:])):
            for zi, (za, zb) in enumerate(zip(z_cuts, z_cuts[1:])):
                color = tones[(zi + xi) % len(tones)]
                mesh.quad(
                    (xa, 0.0, zb),
                    (xb, 0.0, zb),
                    (xb, 0.0, za),
                    (xa, 0.0, za),
                    color,
                )
        self.static_faces.extend(mesh.faces)
        self.base_footprint = [
            (-half_l, -BASE_THICKNESS, -half_w),
            (half_l, -BASE_THICKNESS, -half_w),
            (half_l, -BASE_THICKNESS, half_w),
            (-half_l, -BASE_THICKNESS, half_w),
        ]
        self.label_floor_points = list(self.base_footprint)
        self.shadow_rects = [(-half_l, half_l, -half_w, half_w, -0.0195)]

    def _build_rail(self, rail_length: float) -> None:
        mesh = Mesh()
        half = rail_length / 2
        segments = 6
        cuts = [-half + rail_length * i / segments for i in range(segments + 1)]
        top_strips = (
            (-RAIL_WIDTH / 2, -0.0185, ALU_LIGHT),
            (-0.0185, -0.0135, ALU_DARK),
            (-0.0135, -0.0040, ALU),
            (-0.0040, 0.0040, ALU_LIGHT),
            (0.0040, 0.0135, ALU),
            (0.0135, 0.0185, ALU_DARK),
            (0.0185, RAIL_WIDTH / 2, ALU_LIGHT),
        )
        for xa, xb in zip(cuts, cuts[1:]):
            for za, zb, color in top_strips:
                mesh.quad(
                    (xa, RAIL_TOP, zb),
                    (xb, RAIL_TOP, zb),
                    (xb, RAIL_TOP, za),
                    (xa, RAIL_TOP, za),
                    color,
                )
            mesh.quad(
                (xa, RAIL_BOTTOM, RAIL_WIDTH / 2),
                (xb, RAIL_BOTTOM, RAIL_WIDTH / 2),
                (xb, RAIL_TOP, RAIL_WIDTH / 2),
                (xa, RAIL_TOP, RAIL_WIDTH / 2),
                ALU_SIDE,
            )
            mesh.quad(
                (xb, RAIL_BOTTOM, -RAIL_WIDTH / 2),
                (xa, RAIL_BOTTOM, -RAIL_WIDTH / 2),
                (xa, RAIL_TOP, -RAIL_WIDTH / 2),
                (xb, RAIL_TOP, -RAIL_WIDTH / 2),
                ALU_SIDE,
            )
            # Dark slot lines on the front and back faces.
            mesh.quad(
                (xa, 0.011, RAIL_WIDTH / 2 + 0.0004),
                (xb, 0.011, RAIL_WIDTH / 2 + 0.0004),
                (xb, 0.014, RAIL_WIDTH / 2 + 0.0004),
                (xa, 0.014, RAIL_WIDTH / 2 + 0.0004),
                SLOT,
            )
            mesh.quad(
                (xb, 0.011, -RAIL_WIDTH / 2 - 0.0004),
                (xa, 0.011, -RAIL_WIDTH / 2 - 0.0004),
                (xa, 0.014, -RAIL_WIDTH / 2 - 0.0004),
                (xb, 0.014, -RAIL_WIDTH / 2 - 0.0004),
                SLOT,
            )
        self.static_faces.extend(mesh.faces)

        # Four M5 low-profile screws under the rail hold it to the base.
        feet = Mesh()
        for sx in (-1, 1):
            for sz in (-1, 1):
                x = sx * 0.40
                z = sz * 0.011
                feet.box(
                    (x - 0.010, 0.0, z - 0.006),
                    (x + 0.010, RAIL_BOTTOM, z + 0.006),
                    BLACK_SIDE,
                    top=BLACK_TOP,
                    skip=("bottom",),
                )
        self.static_faces.extend(feet.faces)

    def _build_belt(self) -> None:
        mesh = Mesh()
        belt_top = BELT_Y + self._pitch_radius + 0.0005
        half_width = 0.003
        thickness = 0.0014
        length = 2 * self._pulley_x
        segments = 12
        cuts = [-self._pulley_x + length * i / segments for i in range(segments + 1)]
        for xa, xb in zip(cuts, cuts[1:]):
            mesh.quad(
                (xa, belt_top, half_width),
                (xb, belt_top, half_width),
                (xb, belt_top, -half_width),
                (xa, belt_top, -half_width),
                BELT,
            )
            mesh.quad(
                (xa, belt_top - thickness, half_width),
                (xb, belt_top - thickness, half_width),
                (xb, belt_top, half_width),
                (xa, belt_top, half_width),
                BELT,
            )
        wrap_radius = self._pitch_radius + 0.0005
        for side in (-1, 1):
            start = pi / 2 if side < 0 else -pi / 2
            steps = 6
            cx, cy = side * self._pulley_x, BELT_Y
            for i in range(steps):
                a0 = start + pi * i / steps
                a1 = start + pi * (i + 1) / steps
                p0 = (cx + wrap_radius * cos(a0), cy + wrap_radius * sin(a0))
                p1 = (cx + wrap_radius * cos(a1), cy + wrap_radius * sin(a1))
                mesh.quad(
                    (p0[0], p0[1], -half_width),
                    (p1[0], p1[1], -half_width),
                    (p1[0], p1[1], half_width),
                    (p0[0], p0[1], half_width),
                    BELT,
                )
        self.static_faces.extend(mesh.faces)

    def _build_end_mounts(self) -> None:
        mesh = Mesh()
        rail_half = self._pulley_x - PULLEY_OFFSET
        outer = self._pulley_x + 0.022
        for side in (-1, 1):
            # Low black tray under the pulley, with a back wall and a short
            # front lip. The pulleys stay in view from the front and above.
            lo, hi = sorted((side * (rail_half - 0.002), side * outer))
            mesh.box(
                (lo, 0.002, -0.030),
                (hi, 0.011, 0.030),
                BLACK_SIDE,
                top=BLACK_TOP,
                front=BLACK_ANODIZED,
                back=BLACK_ANODIZED,
                sides=BLACK_SIDE,
                skip=("bottom",),
            )
            lo, hi = sorted((side * (rail_half - 0.004), side * (outer + 0.002)))
            mesh.box(
                (lo, 0.002, -0.032),
                (hi, 0.026, -0.028),
                BLACK_ANODIZED,
                top=BLACK_TOP,
                front=BLACK_ANODIZED,
                back=BLACK_SIDE,
                sides=BLACK_SIDE,
                skip=("bottom",),
            )
            lo, hi = sorted((side * (outer - 0.004), side * outer))
            mesh.box(
                (lo, 0.002, -0.030),
                (hi, 0.018, 0.030),
                BLACK_SIDE,
                top=BLACK_TOP,
                front=BLACK_ANODIZED,
                back=BLACK_ANODIZED,
                sides=BLACK_SIDE,
                skip=("bottom",),
            )
        self.static_faces.extend(mesh.faces)

    def _build_motor(self) -> None:
        mesh = Mesh()
        cx = self._pulley_x
        cy = BELT_Y
        size = 0.0423
        mesh.box(
            (cx - size / 2, cy - size / 2, -0.072),
            (cx + size / 2, cy + size / 2, -0.032),
            BLACK_SIDE,
            top=BLACK_TOP,
            front=BLACK_ANODIZED,
            back=BLACK_SIDE,
            sides=BLACK_ANODIZED,
            skip=("bottom",),
        )
        # Light label on top so the motor reads clearly in the 3D view.
        mesh.quad(
            (cx - 0.013, cy + size / 2 + 0.0003, -0.042),
            (cx + 0.013, cy + size / 2 + 0.0003, -0.042),
            (cx + 0.013, cy + size / 2 + 0.0003, -0.062),
            (cx - 0.013, cy + size / 2 + 0.0003, -0.062),
            (176, 188, 202),
        )
        # Silver M3 corner screws on the visible outer side.
        for z in (-0.041, -0.063):
            for y in (cy - 0.015, cy + 0.015):
                mesh.disc_x(
                    cx + size / 2 + 0.0004, y, z, 0.0018, STEEL, sides=8
                )
        self.static_faces.extend(mesh.faces)

    def _build_electronics(self) -> None:
        mesh = Mesh()
        # ESP32 DevKit V1, laid flat on small standoffs.
        ex0, ex1 = -0.126, -0.072
        ez0, ez1 = 0.083, 0.112
        for x in (ex0 + 0.005, ex1 - 0.005):
            for z in (ez0 + 0.004, ez1 - 0.004):
                mesh.box(
                    (x - 0.0015, 0.0, z - 0.0015),
                    (x + 0.0015, 0.0065, z + 0.0015),
                    BLACK_SIDE,
                    skip=("bottom",),
                )
        mesh.box(
            (ex0, 0.0065, ez0),
            (ex1, 0.0082, ez1),
            PCB_BLACK,
            top=PCB_NAVY,
            front=PCB_BLACK,
            sides=PCB_BLACK,
            skip=("bottom",),
        )
        # Silver ESP32-WROOM-32 shield, dark antenna end, and USB port.
        mesh.box(
            (ex0 + 0.005, 0.0082, ez0 + 0.004),
            (ex0 + 0.028, 0.0110, ez1 - 0.004),
            (188, 200, 214),
            top=(214, 223, 234),
            front=(172, 186, 202),
            sides=(180, 193, 208),
            skip=("bottom",),
        )
        mesh.quad(
            (ex0 + 0.001, 0.0084, ez0 + 0.007),
            (ex0 + 0.005, 0.0084, ez0 + 0.007),
            (ex0 + 0.005, 0.0084, ez1 - 0.007),
            (ex0 + 0.001, 0.0084, ez1 - 0.007),
            (50, 60, 74),
        )
        mesh.box(
            (ex1 - 0.001, 0.0066, ez0 + 0.008),
            (ex1 + 0.005, 0.0110, ez1 - 0.008),
            STEEL,
            top=ALU_LIGHT,
            front=STEEL,
            sides=STEEL_DARK,
            skip=("bottom",),
        )
        # Gold pin headers along the two long sides.
        for z in (ez0 + 0.0015, ez1 - 0.0015):
            mesh.quad(
                (ex0 + 0.004, 0.0085, z + 0.0012),
                (ex1 - 0.004, 0.0085, z + 0.0012),
                (ex1 - 0.004, 0.0085, z - 0.0012),
                (ex0 + 0.004, 0.0085, z - 0.0012),
                GOLD,
            )
        # Small black parts on the ESP32 board.
        mesh.box(
            (ex0 + 0.034, 0.0082, ez0 + 0.007),
            (ex0 + 0.041, 0.0096, ez0 + 0.012),
            PCB_BLACK,
            skip=("bottom",),
        )

        # TMC2209 V1.3 carrier with black heatsink.
        tx0, tx1 = -0.048, -0.026
        tz0, tz1 = 0.083, 0.100
        mesh.box(
            (tx0, 0.0065, tz0),
            (tx1, 0.0080, tz1),
            PCB_PURPLE,
            top=(110, 65, 175),
            front=PCB_PURPLE,
            sides=PCB_PURPLE,
            skip=("bottom",),
        )
        for z in (tz0 + 0.002, tz1 - 0.002):
            mesh.quad(
                (tx0 + 0.002, 0.0082, z + 0.0010),
                (tx1 - 0.002, 0.0082, z + 0.0010),
                (tx1 - 0.002, 0.0082, z - 0.0010),
                (tx0 + 0.002, 0.0082, z - 0.0010),
                GOLD,
            )
        mesh.box(
            (tx0 + 0.003, 0.0080, tz0 + 0.003),
            (tx1 - 0.003, 0.0168, tz1 - 0.003),
            (38, 44, 54),
            top=(58, 66, 80),
            front=(32, 38, 48),
            sides=(42, 49, 60),
            skip=("bottom",),
        )
        mesh.disc_y(
            tx0 + 0.005, 0.0083, tz0 + 0.005, 0.0010, (74, 222, 128), sides=8
        )

        # 220 uF, 50 V bulk capacitor.
        cap_x, cap_z = 0.024, 0.103
        mesh.prism_y(
            cap_x, 0.0065, cap_z, 0.0050, 0.0130, 12, CAP_BLACK,
            cap_color=(52, 58, 68),
        )
        mesh.disc_y(cap_x, 0.0132, cap_z, 0.0041, STEEL, sides=12)
        mesh.quad(
            (cap_x - 0.0022, 0.0134, cap_z - 0.0005),
            (cap_x + 0.0022, 0.0134, cap_z - 0.0005),
            (cap_x + 0.0022, 0.0134, cap_z + 0.0005),
            (cap_x - 0.0022, 0.0134, cap_z + 0.0005),
            STEEL_DARK,
        )

        # 5.5 x 2.5 mm DC input jack with screw terminals.
        jx0, jx1 = -0.262, -0.248
        jz0, jz1 = 0.090, 0.104
        mesh.box(
            (jx0, 0.0, jz0),
            (jx1, 0.0115, jz1),
            BLACK_SIDE,
            top=BLACK_TOP,
            front=BLACK_ANODIZED,
            sides=BLACK_SIDE,
            skip=("bottom",),
        )
        mesh.disc_z(
            (jx0 + jx1) / 2, 0.0057, jz1 + 0.0004, 0.0030, (12, 16, 24), sides=12
        )
        mesh.disc_z(
            (jx0 + jx1) / 2, 0.0057, jz1 + 0.0006, 0.0015, STEEL, sides=10
        )
        for z in (jz0 + 0.004, jz1 - 0.004):
            mesh.disc_y(jx0 + 0.004, 0.0118, z, 0.0014, STEEL, sides=8)

        # 5 A inline fuse holder on the red 24 V wire.
        fx0, fx1 = -0.212, -0.178
        fz0, fz1 = 0.120, 0.130
        mesh.box(
            (fx0, 0.001, fz0),
            (fx1, 0.0075, fz1),
            BLACK_SIDE,
            top=BLACK_TOP,
            front=BLACK_ANODIZED,
            sides=BLACK_SIDE,
            skip=("bottom",),
        )
        for x in (fx0, fx1):
            mesh.box(
                (x - 0.004, 0.0008, fz0 - 0.001),
                (x + 0.004, 0.0088, fz1 + 0.001),
                BLACK_SIDE,
                top=BLACK_TOP,
                skip=("bottom",),
            )
        mesh.quad(
            (fx0 + 0.003, 0.0079, fz0 + 0.004),
            (fx1 - 0.003, 0.0079, fz0 + 0.004),
            (fx1 - 0.003, 0.0079, fz0 + 0.006),
            (fx0 + 0.003, 0.0079, fz0 + 0.006),
            WIRE_RED,
        )

        # Two KW11-3Z-2 roller limit switches near the rail ends.
        for side in (-1, 1):
            sx = side * (self._rail_half - 0.053)
            sz = 0.058
            body_lo, body_hi = sorted((sx - 0.011, sx + 0.011))
            mesh.box(
                (body_lo, 0.0, sz - 0.007),
                (body_hi, 0.010, sz + 0.007),
                BLACK_SIDE,
                top=BLACK_TOP,
                front=BLACK_ANODIZED,
                sides=BLACK_SIDE,
                skip=("bottom",),
            )
            lever_lo = side * (self._rail_half - 0.064)
            lever_hi = side * (self._rail_half - 0.080)
            mesh.box(
                (min(lever_lo, lever_hi), 0.0105, sz - 0.002),
                (max(lever_lo, lever_hi), 0.0120, sz + 0.002),
                STEEL,
                top=ALU_LIGHT,
                front=STEEL,
                sides=STEEL_DARK,
                skip=("bottom",),
            )
            wheel_x = side * (self._rail_half - 0.080)
            mesh.prism_z(
                wheel_x, 0.0135, sz, 0.0036, 0.0050, 10, (25, 31, 41),
                cap_color=(45, 54, 68),
            )
        self.static_faces.extend(mesh.faces)

        # 24 V red and black wires from the jack through the fuse to the driver.
        wires = Mesh()
        wires.ribbon(
            [(-0.248, 0.097), (-0.218, 0.110), (-0.196, 0.125)],
            0.0014,
            0.0024,
            WIRE_RED,
        )
        wires.ribbon(
            [(-0.178, 0.125), (-0.110, 0.128), (-0.048, 0.119), (0.024, 0.108)],
            0.0014,
            0.0024,
            WIRE_RED,
        )
        wires.ribbon(
            [(-0.248, 0.093), (-0.180, 0.117), (-0.050, 0.123), (0.016, 0.108)],
            0.0010,
            0.0024,
            WIRE_BLACK,
        )
        self.static_faces.extend(wires.faces)

    def _build_wiring(self) -> None:
        mesh = Mesh()
        bh = self._base_length / 2
        brick_left = bh + 0.045
        brick_right = brick_left + 0.105
        brick_low = -BASE_THICKNESS
        brick_top = brick_low + 0.033
        brick_z = 0.027
        # Mean Well 24 V desktop supply on the table beside the base.
        mesh.box(
            (brick_left, brick_low, -brick_z),
            (brick_right, brick_top, brick_z),
            BLACK_SIDE,
            top=(52, 61, 77),
            front=BLACK_ANODIZED,
            back=BLACK_ANODIZED,
            sides=BLACK_SIDE,
            skip=("bottom",),
        )
        label_y = brick_top + 0.0003
        mesh.quad(
            (brick_left + 0.014, label_y, 0.018),
            (brick_right - 0.014, label_y, 0.018),
            (brick_right - 0.014, label_y, -0.018),
            (brick_left + 0.014, label_y, -0.018),
            (194, 204, 217),
        )
        for za, zb, x_trim in (
            (-0.011, -0.006, 0.022),
            (-0.002, 0.003, 0.034),
            (0.007, 0.012, 0.048),
        ):
            mesh.quad(
                (brick_left + x_trim, label_y + 0.0003, zb),
                (brick_right - 0.024, label_y + 0.0003, zb),
                (brick_right - 0.024, label_y + 0.0003, za),
                (brick_left + x_trim, label_y + 0.0003, za),
                (92, 104, 121),
            )
        mesh.disc_y(
            brick_left + 0.010,
            label_y + 0.0004,
            0.018,
            0.0016,
            (34, 197, 94),
            sides=8,
        )
        # Output lead from the supply around the base to the DC jack.
        lead = [
            (brick_left - 0.006, -0.004, 0.004),
            (brick_left - 0.016, -0.013, 0.060),
            (bh + 0.018, -0.014, 0.140),
            (bh - 0.025, -0.014, 0.172),
            (0.20, -0.014, 0.174),
            (-0.05, -0.014, 0.174),
            (-0.270, -0.013, 0.158),
            (-0.292, -0.004, 0.130),
            (-0.255, 0.0057, 0.116),
        ]
        mesh.tube(lead, 0.0021, 5, (48, 56, 70))
        mesh.box(
            (brick_left - 0.010, -0.009, -0.004),
            (brick_left + 0.002, 0.001, 0.004),
            BLACK_SIDE,
            top=BLACK_TOP,
            skip=("bottom",),
        )
        mesh.box(
            (-0.260, 0.0028, 0.104),
            (-0.250, 0.0086, 0.116),
            (22, 28, 38),
            top=(45, 54, 68),
            skip=("bottom",),
        )
        # Motor phase cable from the TMC2209 around the rail end to the motor.
        rh = self._rail_half
        motor_lead = [
            (-0.024, 0.012, 0.094),
            (rh * 0.02, 0.004, 0.108),
            (rh * 0.35, 0.0026, 0.116),
            (rh * 0.65, 0.0026, 0.110),
            (rh * 0.90, 0.0026, 0.096),
            (rh + 0.055, 0.004, 0.068),
            (rh + 0.078, 0.018, 0.020),
            (rh + 0.075, 0.034, -0.025),
            (self._pulley_x + 0.015, 0.044, -0.050),
        ]
        mesh.tube(motor_lead, 0.0021, 5, (56, 64, 78))
        self.static_faces.extend(mesh.faces)
        self.label_floor_points.extend(
            [
                (brick_left, brick_low, brick_z),
                (brick_right, brick_low, brick_z),
                (brick_left, brick_low, -brick_z),
                (brick_right, brick_low, -brick_z),
                (bh - 0.025, -BASE_THICKNESS + 0.001, 0.178),
                (0.20, -BASE_THICKNESS + 0.001, 0.178),
                (-0.05, -BASE_THICKNESS + 0.001, 0.178),
            ]
        )
        self.shadow_rects.append((brick_left, brick_right, -brick_z, brick_z, -0.0196))

    def _build_soft_limit_marks(self, simulation_track: float) -> None:
        mesh = Mesh()
        for side in (-1, 1):
            x = side * simulation_track
            mesh.quad(
                (x - 0.0020, 0.0005, 0.076),
                (x + 0.0020, 0.0005, 0.076),
                (x + 0.0020, 0.0005, 0.028),
                (x - 0.0020, 0.0005, 0.028),
                (71, 85, 105),
            )
            self.soft_limit_label_points.append((x, -BASE_THICKNESS, BASE_WIDTH / 2 + 0.003))
        mesh.quad(
            (-0.001, 0.0005, 0.048),
            (0.001, 0.0005, 0.048),
            (0.001, 0.0005, 0.030),
            (-0.001, 0.0005, 0.030),
            (148, 163, 184),
        )
        self.static_faces.extend(mesh.faces)

    def _build_cart_meshes(self) -> None:
        mesh = Mesh()
        # Small V-Slot gantry plate.
        plate_half = 0.0655 / 2
        mesh.box(
            (-plate_half, GANTRY_TOP, -plate_half),
            (plate_half, GANTRY_TOP + GANTRY_THICKNESS, plate_half),
            BLACK_SIDE,
            top=(37, 49, 66),
            front=BLACK_ANODIZED,
            back=BLACK_ANODIZED,
            sides=BLACK_ANODIZED,
            skip=("bottom",),
        )
        # Silver screws on the four wheel positions and two zip ties on the belt.
        for x in (-WHEEL_OFFSET_X, WHEEL_OFFSET_X):
            for z in (-WHEEL_OFFSET_Z, WHEEL_OFFSET_Z):
                mesh.disc_y(
                    x,
                    GANTRY_TOP + GANTRY_THICKNESS + 0.0004,
                    z,
                    0.0030,
                    STEEL,
                    sides=10,
                )
                mesh.disc_y(
                    x,
                    GANTRY_TOP + GANTRY_THICKNESS + 0.0007,
                    z,
                    0.0014,
                    (86, 99, 116),
                    sides=8,
                )
        for x in (-0.027, 0.027):
            mesh.box(
                (x - 0.0020, GANTRY_TOP + GANTRY_THICKNESS, -plate_half - 0.0005),
                (x + 0.0020, GANTRY_TOP + GANTRY_THICKNESS + 0.0014, plate_half + 0.0005),
                (12, 17, 26),
                top=(30, 38, 52),
                skip=("bottom",),
            )
        # 3D-printed blue cart deck.
        mesh.box(
            (-0.031, GANTRY_TOP + GANTRY_THICKNESS, -0.028),
            (0.031, GANTRY_TOP + GANTRY_THICKNESS + 0.0065, 0.028),
            PRINT_BLUE_SIDE,
            top=PRINT_BLUE_TOP,
            front=PRINT_BLUE,
            back=PRINT_BLUE_SIDE,
            sides=PRINT_BLUE,
            skip=("bottom",),
        )
        # Blue printed pivot tower with the 608ZZ bearing ring on its front face.
        deck_top = GANTRY_TOP + GANTRY_THICKNESS + 0.0065
        block_top = PIVOT_Y + 0.006
        mesh.box(
            (-0.017, deck_top, -0.014),
            (0.017, block_top, 0.014),
            PRINT_BLUE_SIDE,
            top=PRINT_BLUE_TOP,
            front=PRINT_BLUE,
            back=PRINT_BLUE_DARK,
            sides=PRINT_BLUE,
            skip=("bottom",),
        )
        # Side cheek details showing the printed bearing housing.
        for x in (-0.017, 0.017):
            mesh.box(
                (x - 0.002, deck_top + 0.006, -0.012),
                (x + 0.002, PIVOT_Y + 0.004, 0.012),
                PRINT_BLUE_TOP if x > 0 else PRINT_BLUE_DARK,
                top=PRINT_BLUE_TOP,
                front=PRINT_BLUE,
                skip=("bottom",),
            )
        # 608ZZ front bearing ring behind the sensor board.
        ring_z = 0.0144
        mesh.disc_z(0.0, PIVOT_Y, ring_z, 0.0110, STEEL, sides=24)
        mesh.disc_z(0.0, PIVOT_Y, ring_z + 0.0003, 0.0088, (104, 117, 134), sides=24)
        mesh.disc_z(0.0, PIVOT_Y, ring_z + 0.0006, 0.0062, STEEL_DARK, sides=18)
        # Second 608ZZ on the back face, and the M8 nyloc nut behind the PCB.
        mesh.disc_z(0.0, PIVOT_Y, -ring_z, 0.0110, STEEL, sides=24, front=False)
        mesh.disc_z(
            0.0, PIVOT_Y, -ring_z - 0.0003, 0.0088, (104, 117, 134), sides=24,
            front=False,
        )
        mesh.disc_z(
            0.0, PIVOT_Y, -ring_z - 0.0006, 0.0062, STEEL_DARK, sides=18,
            front=False,
        )
        mesh.prism_z(
            0.0, PIVOT_Y, 0.0168, 0.0063, 0.0030, 6, STEEL,
            cap_color=ALU_LIGHT,
        )
        # M8 x 40 axle head on the back face.
        mesh.prism_z(
            0.0, PIVOT_Y, -0.0170, 0.0065, 0.0045, 6, STEEL,
            cap_color=ALU_LIGHT,
        )
        # Sensor wires down the front of the pivot tower.
        for i, color in enumerate((WIRE_RED, WIRE_BLACK, WIRE_YELLOW, WIRE_WHITE)):
            x = 0.0105 + i * 0.0014
            mesh.quad(
                (x, deck_top + 0.002, 0.0143),
                (x + 0.0011, deck_top + 0.002, 0.0143),
                (x + 0.0011, PIVOT_Y - 0.006, 0.0143),
                (x, PIVOT_Y - 0.006, 0.0143),
                color,
            )
        # AS5600 breakout PCB on two standoffs in front of the bearing.
        for x in (-0.006, 0.006):
            mesh.box(
                (x - 0.0012, PIVOT_Y - 0.0012, 0.0146),
                (x + 0.0012, PIVOT_Y + 0.0012, 0.0190),
                STEEL_DARK,
                skip=("bottom",),
            )
        pc_z = 0.0190
        mesh.box(
            (-0.0085, PIVOT_Y - 0.0085, pc_z),
            (0.0085, PIVOT_Y + 0.0085, pc_z + 0.0014),
            PCB_PURPLE,
            top=(122, 78, 186),
            front=(101, 58, 164),
            back=(64, 34, 112),
            sides=(78, 42, 133),
            skip=("bottom",),
        )
        # Sensor IC and four corner pads on the front of the PCB.
        mesh.box(
            (-0.0032, PIVOT_Y - 0.0032, pc_z + 0.0014),
            (0.0032, PIVOT_Y + 0.0032, pc_z + 0.0024),
            (15, 23, 42),
            top=(35, 45, 64),
            front=(15, 23, 42),
            sides=(22, 31, 48),
            skip=("bottom",),
        )
        for x in (-0.0066, 0.0066):
            for y in (PIVOT_Y - 0.0066, PIVOT_Y + 0.0066):
                mesh.disc_z(x, y, pc_z + 0.0016, 0.0011, GOLD, sides=8)
        self.cart_faces = mesh.faces

    def _make_wheel_mesh(self) -> None:
        mesh = Mesh()
        # Local origin at the centre of a V-wheel; its axis is vertical.
        mesh.prism_y(
            0.0, 0.0, 0.0, WHEEL_RADIUS, WHEEL_HEIGHT, 12, DELRIN,
            cap_color=(43, 51, 64),
        )
        mesh.disc_y(0.0, WHEEL_HEIGHT / 2 + 0.0003, 0.0, 0.0048, STEEL, sides=12)
        mesh.disc_y(0.0, WHEEL_HEIGHT / 2 + 0.0005, 0.0, 0.0024, (71, 85, 105), sides=10)
        mesh.disc_y(0.0, -WHEEL_HEIGHT / 2 - 0.0003, 0.0, 0.0048, STEEL, sides=12, top=False)
        mesh.prism_y(
            0.0, 0.0, 0.0, WHEEL_RADIUS + 0.0004, 0.0020, 12, (96, 108, 125),
            caps=False,
        )
        # A light rim dot makes the wheel rotation visible.
        mesh.disc_y(
            0.0072, WHEEL_HEIGHT / 2 + 0.0006, 0.0, 0.0016, STEEL_DARK, sides=8
        )
        self._wheel_mesh = mesh

    def _make_pulley_mesh(self) -> None:
        mesh = Mesh()
        # Local origin at the pulley centre; axis along Z. The outer radius
        # follows the 30T GT2 pitch diameter from the actuator specs.
        body_r = self._pitch_radius + 0.0005
        flange_r = body_r + 0.0011
        mesh.prism_z(
            0.0, 0.0, 0.0, body_r, 0.0060, 18, PULLEY,
            cap_color=(184, 197, 212),
        )
        for z in (-0.0034, 0.0034):
            mesh.prism_z(
                0.0, 0.0, z, flange_r, 0.0010, 18, ALU_LIGHT,
                cap_color=(224, 232, 242),
            )
        # Hub, grub screw, and four lightening holes make rotation visible.
        mesh.disc_z(0.0, 0.0, 0.0042, 0.0042, STEEL, sides=16)
        mesh.disc_z(0.0, 0.0, 0.0045, 0.0020, (86, 99, 116), sides=10)
        for i in range(4):
            angle = pi / 2 * i + pi / 4
            x = 0.0062 * cos(angle)
            y = 0.0062 * sin(angle)
            mesh.disc_z(x, y, 0.0043, 0.0017, (98, 112, 130), sides=8)
        mesh.disc_z(0.0050, -0.0048, 0.0044, 0.0009, (38, 45, 55), sides=8)
        self._pulley_mesh = mesh

    def _make_idler_mesh(self) -> None:
        mesh = Mesh()
        # Smooth idler pulley at the left end, axis along Z. A bright metal
        # face with three dark holes makes the rotation easy to see.
        radius = self._pitch_radius + 0.0010
        mesh.prism_z(
            0.0, 0.0, 0.0, radius, 0.0065, 16, (70, 82, 98),
            cap_color=(94, 107, 124),
        )
        mesh.disc_z(0.0, 0.0, 0.0035, radius * 0.86, STEEL, sides=16)
        mesh.disc_z(0.0, 0.0, 0.0037, radius * 0.50, (91, 104, 122), sides=14)
        mesh.prism_z(
            0.0, 0.0, 0.0045, 0.0027, 0.0016, 6, STEEL,
            cap_color=ALU_LIGHT,
        )
        for i in range(3):
            angle = 2 * pi * i / 3
            mesh.disc_z(
                radius * 0.70 * cos(angle),
                radius * 0.70 * sin(angle),
                0.0038,
                0.0012,
                (52, 63, 78),
                sides=8,
            )
        self._idler_mesh = mesh

    def _build_pendulum_mesh(self, pendulum: PendulumParts) -> None:
        mesh = Mesh()
        length = pendulum.rod_length
        radius = 0.004
        # 8 x 6 mm hollow carbon tube, local origin at the pivot.
        mesh.prism_y(
            0.0, length / 2, 0.0, radius, length, 12, CARBON,
            cap_color=(70, 78, 90), caps=False,
        )
        # M6 x 50 steel bolt, three hex nuts, and a printed blue tip plug.
        y = pendulum.tip_distance
        mesh.prism_y(
            0.0, y - 0.012, 0.0, 0.0032, 0.044, 10, STEEL_DARK,
            cap_color=STEEL,
        )
        mesh.prism_y(
            0.0, y - 0.0115, 0.0, 0.0068, 0.0048, 6, STEEL,
            cap_color=ALU_LIGHT,
        )
        for offset in (0.0, 0.0052, 0.0104):
            mesh.prism_y(
                0.0, y - 0.005 + offset, 0.0, 0.0064, 0.0046, 6, STEEL,
                cap_color=ALU_LIGHT,
            )
        mesh.prism_y(
            0.0, length + 0.008, 0.0, 0.0056, 0.010, 12, PRINT_BLUE,
            cap_color=PRINT_BLUE_TOP, start_angle=pi / 12,
        )
        mesh.prism_y(
            0.0, length + 0.015, 0.0, 0.0030, 0.004, 10, STEEL,
            cap_color=ALU_LIGHT,
        )
        self._pendulum_mesh = mesh

    def _make_fit_points(self, pendulum: PendulumParts) -> None:
        half_l = self._base_length / 2
        half_w = BASE_WIDTH / 2
        self.fit_points = []
        for x in (-half_l, half_l):
            for z in (-half_w, half_w):
                self.fit_points.append((x, 0.0, z))
                self.fit_points.append((x, -BASE_THICKNESS, z))
        for x0, x1, z0, z1, y in self.shadow_rects:
            pad = 0.035
            for x, z in (
                (x0 - pad, z0 - pad),
                (x1 + pad, z0 - pad),
                (x1 + pad, z1 + pad),
                (x0 - pad, z1 + pad),
            ):
                self.fit_points.append((x, y, z))
        # Sweep the pendulum envelope over the allowed tilt, allowing for the
        # one step past the failure angle and the radius of the tip weight.
        max_angle = self.simulation.max_angle + radians(3.0)
        extent = pendulum.rod_length + 0.030
        radius = 0.012
        track = self.simulation.track_half_length + 0.020
        for cart_x in (-track, 0.0, track):
            for step in range(-4, 5):
                angle = max_angle * step / 4
                along_x, along_y = sin(angle), cos(angle)
                for side in (-1.0, 1.0):
                    self.fit_points.append(
                        (
                            cart_x + extent * along_x + side * radius * along_y,
                            PIVOT_Y + extent * along_y - side * radius * along_x,
                            0.0,
                        )
                    )
        # Mean Well supply, output lead, and motor cable extents.
        brick_right = half_l + 0.045 + 0.105
        for x in (half_l + 0.035, brick_right + 0.010):
            for y in (-BASE_THICKNESS, -BASE_THICKNESS + 0.033):
                for z in (-0.030, 0.030):
                    self.fit_points.append((x, y, z))
        for x in (0.20, -0.05):
            self.fit_points.append((x, -BASE_THICKNESS, 0.178))
        self.fit_points.append((-0.26, 0.012, 0.118))

    # -------------------------------------------------------------- generic
    def _build_generic(self) -> None:
        track = self.simulation.track_half_length
        rod_length = self.physics.rod_length
        cart_mass = self.physics.cart_mass
        bob_mass = self.physics.pendulum_mass
        cart_width = max(
            0.18, min(0.32, 0.20 * (cart_mass / max(bob_mass, 0.01)) ** 0.25)
        )
        rail_length = 2 * track + 0.20
        base_length = rail_length + 0.16
        base_width = 0.24
        self._pitch_radius = 0.0
        mesh = Mesh(layer=0)
        mesh.box(
            (-base_length / 2, -0.03, -base_width / 2),
            (base_length / 2, 0.0, base_width / 2),
            (203, 213, 225),
            top=GENERIC_BASE,
            front=(203, 213, 225),
            sides=(148, 163, 184),
            split_x=5,
            skip=("bottom",),
        )
        self.static_faces.extend(mesh.faces)
        self.base_footprint = [
            (-base_length / 2, -0.03, -base_width / 2),
            (base_length / 2, -0.03, -base_width / 2),
            (base_length / 2, -0.03, base_width / 2),
            (-base_length / 2, -0.03, base_width / 2),
        ]
        self.label_floor_points = list(self.base_footprint)
        self.shadow_rects = [
            (-base_length / 2, base_length / 2, -base_width / 2, base_width / 2, -0.032)
        ]
        mesh = Mesh()
        mesh.box(
            (-rail_length / 2, 0.0, -0.020),
            (rail_length / 2, 0.022, 0.020),
            GENERIC_RAIL,
            top=(178, 190, 207),
            front=GENERIC_RAIL,
            sides=(100, 116, 139),
            split_x=6,
            skip=("bottom",),
        )
        self.static_faces.extend(mesh.faces)

        cart = Mesh()
        self._generic_cart_width = cart_width
        cart_bottom = 0.044
        cart_top = 0.118
        cart.box(
            (-cart_width / 2, cart_bottom, -0.046),
            (cart_width / 2, cart_top, 0.046),
            GENERIC_CART,
            top=(59, 130, 246),
            front=GENERIC_CART,
            sides=(29, 78, 216),
            skip=("bottom",),
        )
        # A small pivot block and a round axle face on the cart.
        cart.box(
            (-0.030, cart_top, -0.030),
            (0.030, cart_top + 0.024, 0.030),
            (30, 64, 175),
            top=GENERIC_CART,
            front=(37, 99, 235),
            sides=(29, 78, 216),
            skip=("bottom",),
        )
        cart.disc_z(0.0, cart_top + 0.012, 0.0304, 0.0110, (203, 213, 225), sides=16)
        cart.disc_z(0.0, cart_top + 0.012, 0.0307, 0.0052, (71, 85, 105), sides=12)
        self.cart_faces = cart.faces

        self._make_generic_wheel_mesh()
        self._generic_wheel_radius = 0.018
        self._generic_wheels_y = 0.018 + self._generic_wheel_radius
        self._generic_pivot_y = cart_top + 0.024
        self._pendulum_mesh = None
        self._generic_rod_mesh = Mesh()
        self._generic_rod_mesh.prism_y(
            0.0, rod_length / 2, 0.0, 0.016, rod_length, 12, GENERIC_ROD,
            cap_color=(253, 186, 116),
        )
        bob_radius = max(0.040, 0.042 * (bob_mass / 0.2) ** 0.33)
        self._generic_bob_mesh = Mesh()
        self._generic_bob_mesh.prism_y(
            0.0, rod_length, 0.0, bob_radius, bob_radius * 2.1, 14, GENERIC_BOB,
            cap_color=(253, 186, 116),
        )
        self.fit_points = []
        for x in (-base_length / 2, base_length / 2):
            for z in (-base_width / 2, base_width / 2):
                self.fit_points.append((x, 0.0, z))
                self.fit_points.append((x, -0.03, z))
        for x0, x1, z0, z1, y in self.shadow_rects:
            pad = 0.035
            for x, z in (
                (x0 - pad, z0 - pad),
                (x1 + pad, z0 - pad),
                (x1 + pad, z1 + pad),
                (x0 - pad, z1 + pad),
            ):
                self.fit_points.append((x, y, z))
        # Sweep the pendulum and bob over the full allowed tilt so the
        # perspective fit stays correct at every camera angle.
        max_angle = self.simulation.max_angle + radians(3.0)
        extent = rod_length + bob_radius * 1.10
        radial = bob_radius * 1.05
        track = track + 0.020
        for cart_x in (-track, 0.0, track):
            for step in range(-4, 5):
                angle = max_angle * step / 4
                along_x, along_y = sin(angle), cos(angle)
                axis_x = cart_x + extent * along_x
                axis_y = self._generic_pivot_y + extent * along_y
                self.fit_points.append((axis_x, axis_y, radial))
                self.fit_points.append((axis_x, axis_y, -radial))
                for side in (-1.0, 1.0):
                    self.fit_points.append(
                        (
                            axis_x + side * radial * along_y,
                            axis_y - side * radial * along_x,
                            0.0,
                        )
                    )
        self.soft_limit_label_points = []
        self.caption = "Generic cart-pole view"

    def _make_generic_wheel_mesh(self) -> None:
        mesh = Mesh()
        radius = 0.018
        height = 0.016
        mesh.prism_y(
            0.0, 0.0, 0.0, radius, height, 14, DELRIN,
            cap_color=(43, 51, 64),
        )
        mesh.prism_y(
            0.0, 0.0, 0.0, radius + 0.0005, 0.0030, 14, (96, 108, 125),
            caps=False,
        )
        mesh.disc_y(0.0, height / 2 + 0.0003, 0.0, 0.0075, STEEL, sides=12)
        mesh.disc_y(
            0.0, height / 2 + 0.0005, 0.0, 0.0038, (71, 85, 105), sides=10
        )
        mesh.disc_y(
            0.0, -height / 2 - 0.0003, 0.0, 0.0075, STEEL, sides=12, top=False
        )
        mesh.disc_y(
            0.0115, height / 2 + 0.0006, 0.0, 0.0022, STEEL_DARK, sides=8
        )
        self._generic_wheel_mesh = mesh

    def _generic_faces(self, state: State, faces: list[Face]) -> None:
        cart_x = state.x
        faces.extend(transform_faces(self.cart_faces, translate=(cart_x, 0.0, 0.0)))
        if self._generic_wheel_mesh is not None:
            spin = -cart_x / self._generic_wheel_radius
            wheel_mesh = self._generic_wheel_mesh.faces
            for dx in (
                -self._generic_cart_width * 0.31,
                self._generic_cart_width * 0.31,
            ):
                for dz in (-0.034, 0.034):
                    faces.extend(
                        transform_faces(
                            wheel_mesh,
                            translate=(cart_x + dx, self._generic_wheels_y, dz),
                            rotate_y=spin,
                        )
                    )
        if self._generic_rod_mesh is not None:
            faces.extend(
                transform_faces(
                    self._generic_rod_mesh.faces,
                    translate=(cart_x, self._generic_pivot_y, 0.0),
                    rotate_z=-state.angle,
                )
            )
        if self._generic_bob_mesh is not None:
            faces.extend(
                transform_faces(
                    self._generic_bob_mesh.faces,
                    translate=(cart_x, self._generic_pivot_y, 0.0),
                    rotate_z=-state.angle,
                )
            )

    # -------------------------------------------------------------- dynamic
    def faces(self, state: State) -> list[Face]:
        return list(self.static_faces) + self.dynamic_faces(state)

    def dynamic_faces(self, state: State) -> list[Face]:
        faces: list[Face] = []
        if self.build is None:
            self._generic_faces(state, faces)
            return faces

        cart_x = state.x
        # Gantry, deck and sensor move as one cart assembly.
        faces.extend(transform_faces(self.cart_faces, translate=(cart_x, 0.0, 0.0)))

        # Four V-wheels roll on the rail and spin with cart travel.
        spin = -cart_x / WHEEL_RADIUS
        wheel_mesh = self._wheel_mesh.faces if self._wheel_mesh else ()
        for dx in (-WHEEL_OFFSET_X, WHEEL_OFFSET_X):
            for dz in (-WHEEL_OFFSET_Z, WHEEL_OFFSET_Z):
                faces.extend(
                    transform_faces(
                        wheel_mesh,
                        translate=(cart_x + dx, WHEEL_Y, dz),
                        rotate_y=spin,
                    )
                )

        # Belt drives the 30T pulley and the smooth idler.
        if self._pulley_mesh is not None and self._pitch_radius > 0:
            angle = -cart_x / self._pitch_radius
            faces.extend(
                transform_faces(
                    self._pulley_mesh.faces,
                    translate=(self._pulley_x, BELT_Y, 0.0),
                    rotate_z=angle,
                )
            )
        if self._idler_mesh is not None:
            angle = -cart_x / max(self._pitch_radius, 1e-6)
            faces.extend(
                transform_faces(
                    self._idler_mesh.faces,
                    translate=(-self._pulley_x, BELT_Y, 0.0),
                    rotate_z=angle,
                )
            )

        # Pendulum rotates about the pivot, positive tilt leans right.
        if self._pendulum_mesh is not None:
            faces.extend(
                transform_faces(
                    self._pendulum_mesh.faces,
                    translate=(cart_x, PIVOT_Y, 0.0),
                    rotate_z=-state.angle,
                )
            )
        return faces
