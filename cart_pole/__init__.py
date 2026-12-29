"""Cart-pole simulation: physics, balancing controller, and live window."""

from .controller import LQRController
from .physics import CartPolePhysics, State
from .simulation import Simulation
from .hardware import HardwareBuild, KIT_BUILD, LinearActuator, PendulumParts

__all__ = [
    "CartPolePhysics",
    "HardwareBuild",
    "KIT_BUILD",
    "LQRController",
    "LinearActuator",
    "PendulumParts",
    "Simulation",
    "State",
]
