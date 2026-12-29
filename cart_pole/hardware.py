"""Parts and specifications for the real actuator-kit cart-pole.

The live window uses KIT_BUILD by default, so the simulated pendulum uses the
mass, size, sensor, and actuator limits of the selected parts. HARDWARE.md
lists the parts and where their specifications come from.

Mass values are in kilograms and lengths are in meters. Values that are
estimates (printed parts, wire, and fasteners) are marked in the part names.
Weigh the real parts before you tune the firmware.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from math import log2, pi

from .controller import LQRController
from .physics import CartPolePhysics
from .simulation import Simulation

ACTUATOR_KIT_NAME = "BulkMan 3D V-Slot NEMA 17 Linear Actuator Bundle, 1000 mm"


@dataclass(frozen=True)
class LinearActuator:
    """Belt actuator, stepper motor, and driver limits from the kit specs."""

    name: str = ACTUATOR_KIT_NAME
    short_name: str = "BulkMan 1000 mm kit"
    belt_name: str = "GT2"
    rail_length: float = 1.000  # m, V-Slot 2040 extrusion
    travel: float = 0.845  # m, kit travel with the small gantry
    max_force: float = 11.0  # N, kit max force
    max_speed: float = 10_000.0 / 60_000.0  # m/s, kit max speed 10,000 mm/min
    pulley_teeth: int = 30  # GT2 drive pulley in the kit
    belt_pitch: float = 0.002  # m, GT2 pitch
    full_steps_per_turn: int = 200  # 1.8 degree NEMA 17
    microsteps: int = 8  # TMC2209 with MS1 and MS2 tied low

    def __post_init__(self) -> None:
        for field_name in (
            "rail_length",
            "travel",
            "max_force",
            "max_speed",
            "belt_pitch",
        ):
            if getattr(self, field_name) <= 0:
                raise ValueError(f"{field_name} must be greater than zero")
        for field_name in ("pulley_teeth", "full_steps_per_turn", "microsteps"):
            if getattr(self, field_name) <= 0:
                raise ValueError(f"{field_name} must be greater than zero")

    @property
    def steps_per_meter(self) -> float:
        """Microsteps the ESP32 must send to move the cart one meter."""
        return (
            self.full_steps_per_turn
            * self.microsteps
            / (self.pulley_teeth * self.belt_pitch)
        )

    @property
    def step_rate_at_max_speed(self) -> float:
        """Step pulses per second at the rated top speed."""
        return self.steps_per_meter * self.max_speed


@dataclass(frozen=True)
class PendulumParts:
    """A carbon tube with a steel tip weight."""

    rod_name: str = "8 mm x 6 mm carbon fiber tube, 400 mm"
    rod_length: float = 0.400  # m, pivot to the rod end
    rod_mass_per_meter: float = 0.034  # kg/m, 34 g/m carbon tube
    tip_name: str = "M6 x 50 mm steel bolt, 3 M6 nuts, printed tip plug"
    tip_mass: float = 0.0127 + 3 * 0.0025 + 0.002  # kg, about 22.2 g
    tip_distance: float = 0.395  # m, pivot to tip weight center (estimate)

    def __post_init__(self) -> None:
        if self.rod_length <= 0 or self.rod_mass_per_meter <= 0 or self.tip_mass <= 0:
            raise ValueError(
                "rod length, rod mass and tip mass must be greater than zero"
            )
        if not 0 < self.tip_distance <= self.rod_length:
            raise ValueError("tip_distance must be in (0, rod_length]")

    @property
    def rod_mass(self) -> float:
        return self.rod_length * self.rod_mass_per_meter

    @property
    def mass(self) -> float:
        return self.rod_mass + self.tip_mass

    @property
    def com_length(self) -> float:
        """Distance from the pivot to the pendulum center of mass."""
        return (
            self.rod_mass * self.rod_length / 2 + self.tip_mass * self.tip_distance
        ) / self.mass

    @property
    def pivot_inertia(self) -> float:
        """Moment of inertia about the pivot for a uniform rod plus point tip."""
        return (
            self.rod_mass * self.rod_length**2 / 3
            + self.tip_mass * self.tip_distance**2
        )


# Moving mass of the cart. Each entry is (part, mass in kg).
CART_MASS_PARTS: tuple[tuple[str, float], ...] = (
    ("Small V-Slot gantry plate (kit)", 0.040),
    ("4 Delrin solid V-wheel kits, 17.5 g each (kit)", 0.070),
    ("Gantry spacers, screws, tee nuts, ties (estimate)", 0.035),
    ("Moving half of GT2 belt, 2134 mm belt (estimate)", 0.010),
    ("3D-printed cart deck, pivot block, AS5600 mount (estimate)", 0.035),
    ("2 x 608ZZ bearings, 12 g each", 0.024),
    ("M8 x 40 pivot bolt and M8 nyloc nut (estimate)", 0.024),
    ("AS5600 module, magnet, connectors and wire (estimate)", 0.009),
)


@dataclass(frozen=True)
class HardwareBuild:
    """The selected real parts, and the simulation values taken from them.

    The simulation assumes the cart position and speed are known from stepper
    step counts after homing, with no missed steps. The controller sees the
    angle rounded to the AS5600 resolution. The actuator can use its full
    max_force up to max_speed. Friction and the motor force-speed curve are not
    modeled. The controller runs every 5 ms and physics advances every 1 ms.
    """

    actuator: LinearActuator = field(default_factory=LinearActuator)
    pendulum: PendulumParts = field(default_factory=PendulumParts)
    cart_mass_parts: tuple[tuple[str, float], ...] = CART_MASS_PARTS
    soft_limit: float = 0.30  # m, firmware track limit each side
    control_period: float = 0.005  # s, 200 Hz control loop
    sensor_counts_per_turn: int = 4096  # AS5600, 12-bit
    sensor_name: str = "AS5600"

    def __post_init__(self) -> None:
        if self.soft_limit <= 0:
            raise ValueError("soft_limit must be greater than zero")
        if self.soft_limit > self.actuator.travel / 2:
            raise ValueError("soft_limit must fit inside the actuator travel")
        if self.control_period <= 0:
            raise ValueError("control_period must be greater than zero")
        if self.sensor_counts_per_turn <= 0:
            raise ValueError("sensor_counts_per_turn must be greater than zero")
        if not self.cart_mass_parts or any(
            mass <= 0 or not name for name, mass in self.cart_mass_parts
        ):
            raise ValueError("cart mass parts need a name and a mass above zero")

    @property
    def cart_mass(self) -> float:
        """Total moving mass of the cart in kg."""
        return sum(mass for _, mass in self.cart_mass_parts)

    @property
    def angle_resolution(self) -> float:
        """Angle in radians for one AS5600 count."""
        return 2 * pi / self.sensor_counts_per_turn

    @property
    def sensor_bits(self) -> int:
        """Resolution of the angle sensor in bits."""
        return round(log2(self.sensor_counts_per_turn))

    def make_physics(self) -> CartPolePhysics:
        """Build the physics model from the parts."""
        pendulum = self.pendulum
        return CartPolePhysics(
            cart_mass=self.cart_mass,
            pendulum_mass=pendulum.mass,
            rod_length=pendulum.rod_length,
            pendulum_com_length=pendulum.com_length,
            pendulum_inertia=pendulum.pivot_inertia,
        )

    def make_simulation(self, seed: int | None = None) -> Simulation:
        """Build the live simulation for this hardware with all limits on."""
        physics = self.make_physics()
        controller = LQRController(
            physics,
            max_force=self.actuator.max_force,
            sample_time=self.control_period,
        )
        return Simulation(
            physics=physics,
            controller=controller,
            track_half_length=self.soft_limit,
            seed=seed,
            max_speed=self.actuator.max_speed,
            controller_period=self.control_period,
            angle_resolution=self.angle_resolution,
            time_step=0.001,
            track_limit_message="Cart hit the soft limit",
        )


KIT_BUILD = HardwareBuild()
