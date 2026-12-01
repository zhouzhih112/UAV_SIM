"""Pure-Python DT-LSTM fixed-time controller core.

This package deliberately has no ROS/PX4 dependency.  ROS integration is a
later phase and must consume :class:`DTControllerCore` through a thin adapter.
"""

from .dt_controller_core import DTControllerCore, ControllerParameters

__all__ = ["DTControllerCore", "ControllerParameters"]
