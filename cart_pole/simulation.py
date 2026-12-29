"""Run the cart-pole model with a controller, step by step."""

from __future__ import annotations

from math import radians
from random import Random
from typing import Callable

from .controller import LQRController
from .physics import CartPolePhysics, State


class Simulation:
    """A cart-pole that balances until it falls over or leaves the track.

    Optional actuator and sensor limits:
    - max_speed: cart speed cap in m/s. At the cap, the actuator cannot push
      the cart farther in that direction.
    - controller_period: seconds between controller updates. The force is held
      between updates. If None, the controller runs at every physics step.
    - angle_resolution: radians per sensor count. The controller sees the
      angle rounded to this step. If None, the angle is exact.
    - time_step: seconds per physics step (default 0.002).
    - track_limit_message: failure text when the cart passes track_half_length.
    """

    def __init__(
        self,
        physics: CartPolePhysics | None = None,
        controller: Callable[[State], float] | None = None,
        track_half_length: float = 1.2,
        max_angle: float = radians(60.0),
        reset_angle: float = radians(6.0),
        seed: int | None = None,
        max_speed: float | None = None,
        controller_period: float | None = None,
        angle_resolution: float | None = None,
        time_step: float = 0.002,
        track_limit_message: str = "Cart left the track",
    ) -> None:
        if track_half_length <= 0:
            raise ValueError("track_half_length must be greater than zero")
        if not 0 < max_angle < radians(90.0):
            raise ValueError("max_angle must be between 0 and 90 degrees")
        if not 0 <= reset_angle <= max_angle:
            raise ValueError("reset_angle must be between 0 and max_angle")
        if max_speed is not None and max_speed <= 0:
            raise ValueError("max_speed must be greater than zero")
        if controller_period is not None and controller_period <= 0:
            raise ValueError("controller_period must be greater than zero")
        if angle_resolution is not None and angle_resolution <= 0:
            raise ValueError("angle_resolution must be greater than zero")
        if time_step <= 0:
            raise ValueError("time_step must be greater than zero")
        if not track_limit_message:
            raise ValueError("track_limit_message must not be empty")

        self.physics = physics or CartPolePhysics()
        self.controller = controller or LQRController(self.physics)
        self.track_half_length = track_half_length
        self.max_angle = max_angle
        self.reset_angle = reset_angle
        self.max_speed = max_speed
        self.controller_period = controller_period
        self.angle_resolution = angle_resolution
        self.time_step = time_step
        self.track_limit_message = track_limit_message
        self._random = Random(seed)
        self._pending_time = 0.0
        self._time_to_control = 0.0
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
        self._time_to_control = 0.0

    def advance(self, elapsed: float) -> None:
        """Advance the simulation by elapsed seconds in fixed small steps."""
        if elapsed <= 0 or not self.running:
            return

        self._pending_time += elapsed
        while self._pending_time >= self.time_step and self.running:
            if self.controller_period is None or self._time_to_control <= 1e-12:
                command = self.controller(self._measured_state())
                self.force = self._limit_force_for_speed(command)
                if self.controller_period is not None:
                    self._time_to_control += self.controller_period

            self.state = self.physics.step(self.state, self.force, self.time_step)
            if self.max_speed is not None:
                self.state = _limit_velocity(self.state, self.max_speed)

            self.time += self.time_step
            self._pending_time -= self.time_step
            if self.controller_period is not None:
                self._time_to_control -= self.time_step
            self._stop_if_out_of_bounds()

    def _measured_state(self) -> State:
        """Return the state the controller sees, with a quantized angle."""
        if self.angle_resolution is None:
            return self.state
        count = round(self.state.angle / self.angle_resolution)
        return self.state._replace(angle=count * self.angle_resolution)

    def _limit_force_for_speed(self, force: float) -> float:
        """Stop pushing the cart farther once it reaches the speed cap."""
        if self.max_speed is None:
            return force
        velocity = self.state.x_velocity
        if velocity >= self.max_speed and force > 0.0:
            return 0.0
        if velocity <= -self.max_speed and force < 0.0:
            return 0.0
        return force

    def _stop_if_out_of_bounds(self) -> None:
        if abs(self.state.angle) > self.max_angle:
            self.running = False
            self.failure_reason = "Pendulum fell"
        elif abs(self.state.x) > self.track_half_length:
            self.running = False
            self.failure_reason = self.track_limit_message

        if not self.running:
            self._pending_time = 0.0


def _limit_velocity(state: State, max_speed: float) -> State:
    """Keep the cart speed inside plus or minus max_speed."""
    velocity = min(max_speed, max(-max_speed, state.x_velocity))
    if velocity == state.x_velocity:
        return state
    return state._replace(x_velocity=velocity)
