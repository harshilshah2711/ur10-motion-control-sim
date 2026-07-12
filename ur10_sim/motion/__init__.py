"""Motion scenarios: solve the target and build the demo trajectory."""

from .solve_target import solve_target
from .waypoint_trajectory import waypoint_trajectory

__all__ = ["solve_target", "waypoint_trajectory"]
