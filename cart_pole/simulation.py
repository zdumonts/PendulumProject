"""Run the cart-pole model with a controller, step by step."""

from __future__ import annotations

from math import radians
from random import Random
from typing import Callable

from .controller import LQRController
from .physics import CartPolePhysics, State


class Simulation:
    """A cart-pole that balances until it falls over or leaves the track."""

    def __init__(
        self,
        physics: CartPolePhysics | None = None,
        controller: Callable[[State], float] | None = None,
        track_half_length: float = 1.2,
        max_angle: float = radians(60.0),
        reset_angle: float = radians(6.0),
        seed: int | None = None,
    ) -> None:
        if track_half_length <= 0:
            raise ValueError("track_half_length must be greater than zero")
        if not 0 < max_angle < radians(90.0):
            raise ValueError("max_angle must be between 0 and 90 degrees")
        if not 0 <= reset_angle <= max_angle:
            raise ValueError("reset_angle must be between 0 and max_angle")

        self.physics = physics or CartPolePhysics()
        self.controller = controller or LQRController(self.physics)
        self.track_half_length = track_half_length
        self.max_angle = max_angle
        self.reset_angle = reset_angle

        self.time_step = 0.002  # seconds per physics step (500 steps per second)
        self._random = Random(seed)
        self._pending_time = 0.0
        self.reset()

    def reset(self, angle: float | None = None) -> None:
        """Put the cart at the center with a small random tilt and no speed."""
        if angle is None:
            angle = self._random.uniform(-self.reset_angle, self.reset_angle)

        self.state = State(x=0.0, x_velocity=0.0, angle=angle, angle_velocity=0.0)
        self.time = 0.0
        self.force = 0.0
        self.running = True
        self.failure_reason: str | None = None
        self._pending_time = 0.0

    def advance(self, elapsed: float) -> None:
        """Advance the simulation by elapsed seconds in fixed small steps."""
        if elapsed <= 0 or not self.running:
            return

        self._pending_time += elapsed
        while self._pending_time >= self.time_step and self.running:
            force = self.controller(self.state)
            self.state = self.physics.step(self.state, force, self.time_step)
            self.force = force
            self.time += self.time_step
            self._pending_time -= self.time_step
            self._stop_if_out_of_bounds()

    def _stop_if_out_of_bounds(self) -> None:
        if abs(self.state.angle) > self.max_angle:
            self.running = False
            self.failure_reason = "Pendulum fell"
        elif abs(self.state.x) > self.track_half_length:
            self.running = False
            self.failure_reason = "Cart left the track"

        if not self.running:
            self._pending_time = 0.0
