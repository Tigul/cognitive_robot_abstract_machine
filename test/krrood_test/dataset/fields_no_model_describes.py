"""
Classes with a field the statements about them state, but no model of them describes.
"""

from __future__ import annotations

from dataclasses import dataclass, field

from krrood.patterns.field_metadata import ParameterizationMetadata
from krrood.symbol_graph.symbol_graph import Symbol

from .example_classes import KRROODPosition

# %% fields no model describes


@dataclass(kw_only=True)
class MoveThroughWaypoints(Symbol):
    """
    A move to a target whose waypoints are stated for each move, not chosen by a model.
    """

    target: KRROODPosition
    """
    Where the move ends.
    """

    waypoints: list[KRROODPosition] = field(
        default_factory=list,
        metadata=ParameterizationMetadata(parameterize=False).as_dict(),
    )
    """
    The positions the move passes on its way to the target.
    """
