"""Physics for a cart on a track with a pendulum on top."""

from __future__ import annotations

from dataclasses import dataclass
from math import cos, sin
from typing import NamedTuple


class State(NamedTuple):
    """The four values that describe the cart-pole.

    Position is in meters and positive to the right.
    The angle is in radians, measured from upright, and positive clockwise.
    """

    x: float
    x_velocity: float
    angle: float
    angle_velocity: float


@dataclass(frozen=True)
class CartPolePhysics:
    """Equations of motion.

    A force in newtons pushes the cart to the right when it is positive.

    By default the rod has no mass and the pendulum is a point mass at the rod
    end. For a real rod with a tip weight, also give pendulum_com_length and
    pendulum_inertia. Then the pendulum is a rigid body: pendulum_com_length is
    the distance from the pivot to its center of mass, and pendulum_inertia is
    its moment of inertia about the pivot.
    """

    gravity: float = 9.81
    cart_mass: float = 1.0
    pendulum_mass: float = 0.2
    rod_length: float = 0.6
    pendulum_com_length: float | None = None
    pendulum_inertia: float | None = None

    def __post_init__(self) -> None:
        for name in ("gravity", "cart_mass", "pendulum_mass", "rod_length"):
            if getattr(self, name) <= 0:
                raise ValueError(f"{name} must be greater than zero")

        if (self.pendulum_com_length is None) != (self.pendulum_inertia is None):
            raise ValueError(
                "pendulum_com_length and pendulum_inertia must be given together"
            )
        if self.pendulum_com_length is not None and self.pendulum_inertia is not None:
            if not 0 < self.pendulum_com_length <= self.rod_length:
                raise ValueError("pendulum_com_length must be in (0, rod_length]")
            minimum_inertia = self.pendulum_mass * self.pendulum_com_length**2
            if self.pendulum_inertia < minimum_inertia:
                raise ValueError(
                    "pendulum_inertia is too small for the mass and center of mass"
                )

    @property
    def center_of_mass_length(self) -> float:
        """Distance from the pivot to the pendulum center of mass."""
        if self.pendulum_com_length is None:
            return self.rod_length
        return self.pendulum_com_length

    @property
    def inertia_about_pivot(self) -> float:
        """Moment of inertia of the pendulum about the pivot."""
        if self.pendulum_inertia is None:
            return self.pendulum_mass * self.rod_length**2
        return self.pendulum_inertia

    def acceleration(self, state: State, force: float) -> tuple[float, float]:
        """Return (cart acceleration, angular acceleration) for a force."""
        _, _, angle, angle_velocity = state
        s = sin(angle)
        c = cos(angle)

        lever = self.center_of_mass_length
        inertia = self.inertia_about_pivot
        total_mass = self.cart_mass + self.pendulum_mass
        swing_force = self.pendulum_mass * lever * s * angle_velocity * angle_velocity
        determinant = total_mass * inertia - (self.pendulum_mass * lever * c) ** 2

        angular_acceleration = (
            total_mass * self.pendulum_mass * self.gravity * lever * s
            - self.pendulum_mass * lever * c * (force + swing_force)
        ) / determinant

        cart_acceleration = (
            inertia * (force + swing_force)
            - self.pendulum_mass
            * self.pendulum_mass
            * self.gravity
            * lever
            * lever
            * s
            * c
        ) / determinant

        return cart_acceleration, angular_acceleration

    def derivative(self, state: State, force: float) -> State:
        """Return the rate of change of the state."""
        x_acceleration, angular_acceleration = self.acceleration(state, force)
        return State(
            state.x_velocity,
            x_acceleration,
            state.angle_velocity,
            angular_acceleration,
        )

    def step(self, state: State, force: float, dt: float) -> State:
        """Advance the state by dt seconds using the classic Runge-Kutta method."""
        if dt <= 0:
            raise ValueError("dt must be greater than zero")

        k1 = self.derivative(state, force)
        k2 = self.derivative(_shift(state, k1, dt / 2), force)
        k3 = self.derivative(_shift(state, k2, dt / 2), force)
        k4 = self.derivative(_shift(state, k3, dt), force)

        return State(
            *(
                value + dt * (a + 2 * b + 2 * c + d) / 6
                for value, a, b, c, d in zip(state, k1, k2, k3, k4)
            )
        )


def _shift(state: State, derivative: State, dt: float) -> State:
    """Move along a derivative for dt seconds."""
    return State(*(value + rate * dt for value, rate in zip(state, derivative)))
