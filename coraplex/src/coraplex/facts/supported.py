"""
Whether a body rests on anything, whatever it rests on.
"""

from __future__ import annotations

from dataclasses import dataclass

from coraplex.facts.base import Fact
from cramph.context import StatechartContext
from semantic_digital_twin.reasoning.predicates import SupportedBy
from semantic_digital_twin.world_description.world_entity import Body

# %% the fact


@dataclass(kw_only=True, unsafe_hash=True)
class Supported(Fact):
    """
    Whether some other body holds :attr:`body` up, as
    :class:`~semantic_digital_twin.reasoning.predicates.SupportedBy` judges it.
    """

    body: Body
    """
    The body that may be resting on something.
    """

    def is_true(self, *, context: StatechartContext) -> bool:
        return any(
            SupportedBy(supported=self.body, supporting=other)()
            for other in context.world.bodies_with_collision
            if other is not self.body
        )
