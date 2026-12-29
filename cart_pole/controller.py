"""A balancing controller for the cart-pole, using only the standard library."""

from __future__ import annotations

from .physics import CartPolePhysics, State

Matrix = list[list[float]]


class LQRController:
    """Keep the pendulum upright and the cart near the track center.

    LQR (linear-quadratic regulator) computes one fixed set of four gains
    from the physical parameters. Each step, the force is the negative sum
    of the gains times the state: cart position, cart speed, tilt and tilt speed.
    """

    SAMPLE_TIME = 0.005  # seconds, used only to design the gains
    TOLERANCE = 1e-9
    MAX_ITERATIONS = 50_000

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

    @classmethod
    def _design(
        cls, physics: CartPolePhysics, angle_weight: float, force_weight: float
    ) -> list[float]:
        """Compute the LQR gain for the linear model around upright."""
        cart = physics.cart_mass
        bob = physics.pendulum_mass
        length = physics.rod_length
        gravity = physics.gravity
        dt = cls.SAMPLE_TIME

        # Linearized equations around x = 0 and angle = 0.
        a = [
            [0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, -bob * gravity / cart, 0.0],
            [0.0, 0.0, 0.0, 1.0],
            [0.0, 0.0, (cart + bob) * gravity / (cart * length), 0.0],
        ]
        b = [[0.0], [1.0 / cart], [0.0], [-1.0 / (cart * length)]]

        # Discretize the model with a small step: x_next = a_d x + b_d force.
        a_d = [
            [(1.0 if i == j else 0.0) + a[i][j] * dt for j in range(4)]
            for i in range(4)
        ]
        b_d = [[value[0] * dt] for value in b]

        # Cost weights: position, speed, angle, angular speed, and force.
        weights = (1.0, 1.0, angle_weight, 1.0)
        q_d = [
            [dt * weights[j] if i == j else 0.0 for j in range(4)]
            for i in range(4)
        ]
        r_d = force_weight * dt

        # Solve the discrete Riccati equation by repeated updates.
        # The update uses small 4x4 matrix products, so no matrix library is needed.
        p = [row[:] for row in q_d]
        a_d_t = _transpose(a_d)
        b_d_t = _transpose(b_d)

        for _ in range(cls.MAX_ITERATIONS):
            btp = _matmul(b_d_t, p)
            numerator = _matmul(btp, a_d)
            denominator = r_d + _matmul(btp, b_d)[0][0]
            gain = [[value / denominator for value in numerator[0]]]

            closed_loop = _subtract(a_d, _matmul(b_d, gain))
            p_next = _add(q_d, _matmul(_matmul(a_d_t, p), closed_loop))

            change = max(
                abs(p_next[i][j] - p[i][j]) for i in range(4) for j in range(4)
            )
            p = p_next
            if change < cls.TOLERANCE:
                return gain[0]

        raise RuntimeError("Could not compute a stabilizing controller")

    def __call__(self, state: State) -> float:
        """Return the cart force in newtons for the current state."""
        force = -sum(gain * value for gain, value in zip(self.gains, state))
        return min(self.max_force, max(-self.max_force, force))


def _matmul(a: Matrix, b: Matrix) -> Matrix:
    rows, shared, columns = len(a), len(b), len(b[0])
    return [
        [sum(a[i][k] * b[k][j] for k in range(shared)) for j in range(columns)]
        for i in range(rows)
    ]


def _transpose(a: Matrix) -> Matrix:
    return [list(row) for row in zip(*a)]


def _add(a: Matrix, b: Matrix) -> Matrix:
    return [[x + y for x, y in zip(row_a, row_b)] for row_a, row_b in zip(a, b)]


def _subtract(a: Matrix, b: Matrix) -> Matrix:
    return [[x - y for x, y in zip(row_a, row_b)] for row_a, row_b in zip(a, b)]
