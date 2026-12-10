"""
The base classes of the nodes Giskard ticks, which name Giskard as their framework.
"""

from __future__ import annotations

from dataclasses import dataclass

from krrood.patterns.classproperty import classproperty

from cramph.data_types import Framework
from cramph.node import StatechartNode, TerminalNode


@dataclass(eq=False, repr=False, kw_only=True)
class GiskardTickedNode(StatechartNode):
    """
    A node that Giskard ticks, which every node class of giskardpy inherits.

    .. warning::
        A subclass lists this class before every other base that derives from
        :class:`~cramph.node.StatechartNode`, since a dataclass takes a field's default
        from the first such base.
    """

    ticking_framework: Framework | None = Framework.GISKARDPY
    """
    Giskard, see :attr:`~cramph.node.StatechartNode.ticking_framework`.
    """


@dataclass(eq=False, repr=False, kw_only=True)
class GiskardTickedTerminalNode(GiskardTickedNode, TerminalNode):
    """
    A terminal node whose observation reads what only Giskard holds, such as its
    controller or its collisions, so that Giskard alone ticks it and every other
    framework takes its states from Giskard's updates.
    """

    @classproperty
    def is_ticked_by_every_framework(cls) -> bool:
        """
        Giskard alone ticks it, see
        :attr:`~cramph.node.StatechartNode.is_ticked_by_every_framework`.
        """
        return False
