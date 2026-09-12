"""Paper-consistent cooperative-control mathematics.

This package is deliberately ROS-free.  The four-follower topology and fixed
formation offsets are explicit extensions of the three-follower numerical
example in Yang et al.; individual equations are identified in each module.
"""

from .modes import (
    OFF,
    PAPER_FULL_RFTCC,
    PAPER_GRAPH_ONLY,
    PAPER_OUTER_PX4_INNER,
    parse_paper_rftcc_mode,
)

__all__ = [
    "OFF",
    "PAPER_GRAPH_ONLY",
    "PAPER_OUTER_PX4_INNER",
    "PAPER_FULL_RFTCC",
    "parse_paper_rftcc_mode",
]
