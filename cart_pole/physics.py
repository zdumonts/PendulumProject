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

    The rod is massless. The pendulum mass is a point mass at the rod end.
    A force in newtons pushes the cart to the right when it is positive.
    """

    gravity: float = 9.81
    cart_mass: float = 1.0
    pendulum_mass: float = 0.2
    rod_length: float = 0.6

    def __post_init__(self) -> None:
        for name in ("gravity", "cart_mass", "pendulum_mass", "rod_length"):
            if getattr(self, name) <= 0:
                raise ValueError(f"{name} must be greater than zero")

    def acceleration(self, state: State, force: float) -> tuple[float, float]:
        """Return (cart acceleration, angular acceleration) for a force."""
        _, _, angle, angle_velocity = state
        s = sin(angle)
        c = cos(angle)

        total_mass = self.cart_mass + self.pendulum_mass
        denominator = self.cart_mass + self.pendulum_mass * s * s
        rod_mass = self.pendulum_mass * self.rod_length

        angular_acceleration = (
            total_mass * self.gravity * s
            - c * (force + rod_mass * s * angle_velocity * angle_velocity)
        ) / (self.rod_length * denominator)

        cart_acceleration = (
            force
            + rod_mass * s * angle_velocity * angle_velocity
            - rod_mass * c * angular_acceleration
        ) / total_mass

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
