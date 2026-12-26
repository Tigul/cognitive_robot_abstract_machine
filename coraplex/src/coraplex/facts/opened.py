"""
Whether a mechanism, such as a drawer or a door, is opened.
"""

from __future__ import annotations

from dataclasses import dataclass

from coraplex.facts.base import Fact
from cramph.context import StatechartContext
from semantic_digital_twin.world_description.connections import ActiveConnection1DOF

# %% the fact


@dataclass(kw_only=True, unsafe_hash=True)
class Opened(Fact):
    """
    Whether :attr:`mechanism` has moved from its lower limit by more than
    :attr:`opened_fraction` of its travel.

    .. note::
        A mechanism that is ajar by less than that counts as not opened. This is not
        an exact description, but it fits how plans treat a container: opened or not.
    """

    mechanism: ActiveConnection1DOF
    """
    The connection a container moves along, such as the joint of a drawer.
    """

    opened_fraction: float = 0.25
    """
    The share of the travel of :attr:`mechanism`, from its lower to its upper limit, it
    has to be moved by to count as opened.
    """

    def is_true(self, *, context: StatechartContext) -> bool:
        limits = self.mechanism.dof.limits
        lower = limits.lower.position
        upper = limits.upper.position
        return self.mechanism.position > lower + self.opened_fraction * (upper - lower)
