"""A balancing controller for the cart-pole."""

from __future__ import annotations

import numpy as np

from .physics import CartPolePhysics, State


class LQRController:
    """Keep the pendulum upright and the cart near the track center.

    LQR (linear-quadratic regulator) computes one fixed set of four gains
    from the physical parameters. Each step, the force is the negative sum
    of the gains times the state: cart position, cart speed, tilt and tilt speed.
    """

    def __init__(
        self,
        physics: CartPolePhysics,
        max_force: float = 20.0,
        angle_weight: float = 10.0,
        force_weight: float = 0.1,
    ) -> None:
        if max_force <= 0:
            raise ValueError("max_force must be greater than zero")
        if angle_weight <= 0 or force_weight <= 0:
            raise ValueError("cost weights must be greater than zero")

        self.max_force = max_force
        self.gains = self._design(physics, angle_weight, force_weight)

    @staticmethod
    def _design(
        physics: CartPolePhysics, angle_weight: float, force_weight: float
    ) -> np.ndarray:
        """Compute the LQR gain for the linear model around upright."""
        cart = physics.cart_mass
        bob = physics.pendulum_mass
        length = physics.rod_length
        gravity = physics.gravity

        # Linearized equations around x = 0 and angle = 0.
        a = np.array(
            [
                [0.0, 1.0, 0.0, 0.0],
                [0.0, 0.0, -bob * gravity / cart, 0.0],
                [0.0, 0.0, 0.0, 1.0],
                [0.0, 0.0, (cart + bob) * gravity / (cart * length), 0.0],
            ]
        )
        b = np.array([[0.0], [1.0 / cart], [0.0], [-1.0 / (cart * length)]])

        # Cost weights: position, speed, angle, angular speed, and force.
        q = np.diag([1.0, 1.0, angle_weight, 1.0])

        # The stable eigenvectors of the Hamiltonian matrix give the
        # stabilizing solution P of the Riccati equation: P = V2 @ inv(V1).
        hamiltonian = np.block(
            [[a, -b @ b.T / force_weight], [-q, -a.T]]
        )
        eigenvalues, eigenvectors = np.linalg.eig(hamiltonian)
        stable = eigenvectors[:, eigenvalues.real < 0.0]
        if stable.shape[1] != a.shape[0]:
            raise RuntimeError("Could not compute a stabilizing controller")

        cost_to_go = stable[4:] @ np.linalg.inv(stable[:4])
        gain = (b.T @ cost_to_go.real) / force_weight
        return gain.ravel()

    def __call__(self, state: State) -> float:
        """Return the cart force in newtons for the current state."""
        force = -float(self.gains @ np.asarray(state))
        return float(np.clip(force, -self.max_force, self.max_force))
