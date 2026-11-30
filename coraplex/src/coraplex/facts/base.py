"""
What every fact is: a statement about the world that a contract can name.
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass

import krrood.symbolic_math.symbolic_math as sm
from cramph.context import StatechartContext
from krrood.entity_query_language.predicate import Predicate
from semantic_digital_twin.world import World

# %% facts


@dataclass(kw_only=True, eq=False)
class Fact(Predicate, ABC):
    """
    A statement about the world that the contract of an action can name.

    Two facts of the same type with equal fields are the same statement, so every
    concrete fact is declared with ``@dataclass(kw_only=True, unsafe_hash=True)``.
    """

    def is_true(self, *, context: StatechartContext) -> bool:
        """
        :param context: The context of the statechart the fact is checked in.
        :return: Whether the fact is true as `context` judges it, which by default is the
            fact's own evaluation.
        """
        return self()


@dataclass(kw_only=True, eq=False)
class ObservableFact(Fact, ABC):
    """
    A fact whose truth can also be read on every tick from the state of the world, as
    the observation of a statechart node.
    """

    @abstractmethod
    def build_observation(self, *, world: World) -> sm.Scalar:
        """
        :param world: The world whose state the observation reads.
        :return: A trinary expression that is true only where the fact is true, false
            only where it is false, and unknown where the state alone cannot tell.
        """
