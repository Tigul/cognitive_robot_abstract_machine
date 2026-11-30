"""
Whether a body rests on anything, whatever it rests on.
"""

from __future__ import annotations

from dataclasses import dataclass

from coraplex.plans.contracts import Fact
from krrood.entity_query_language.predicate import RenderedFields
from krrood.entity_query_language.verbalization.fragments.base import (
    VerbalizationFragment,
)
from krrood.entity_query_language.verbalization.vocabulary.parts_of_speech import (
    Adjective,
    Copula,
    Noun,
    clause,
)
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

    @classmethod
    def _verbalization_fragment_(
        cls, *, fields: RenderedFields
    ) -> VerbalizationFragment:
        """
        Reads as *"the body is supported"*.

        :param fields: The rendered fragment for each field, keyed by field name.
        """
        return clause(
            Noun(content=fields["body"]), Copula(), Adjective(word="supported")
        )

    def __call__(self) -> bool:
        return any(
            SupportedBy(supported=self.body, supporting=other)()
            for other in self.body._world.bodies_with_collision
            if other is not self.body
        )
