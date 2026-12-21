"""
What every fact is: a statement about the world that a contract can name.
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass

from typing_extensions import Self

import krrood.symbolic_math.symbolic_math as sm
from coraplex.facts.exceptions import FactAboutOpenObject
from cramph.context import StatechartContext
from krrood.entity_query_language.core.base_expressions import SymbolicExpression

# %% facts


@dataclass(kw_only=True, eq=False)
class Fact(ABC):
    """
    A statement about the world that the contract of an action can name.

    Two facts of the same type with equal fields are the same statement, so every
    concrete fact is declared with ``@dataclass(kw_only=True, unsafe_hash=True)``.
    """

    def __post_init__(self) -> None:
        """
        :raises FactAboutOpenObject: If a field is a symbolic expression.
        """
        for field_name, value in vars(self).items():
            if isinstance(value, SymbolicExpression):
                raise FactAboutOpenObject(fact_type=type(self), field_name=field_name)

    def anchored(self, *, context: StatechartContext) -> Self:
        """
        :param context: The context of the statechart the fact is checked in.
        :return: The same statement with every place it names relative to something
            that moves read now, so it keeps naming that place. A fact naming no such
            place is returned as it is.
        """
        return self

    @abstractmethod
    def is_true(self, *, context: StatechartContext) -> bool:
        """
        :param context: The context of the statechart the fact is checked in.
        :return: Whether the fact is true as `context` judges it.
        """


@dataclass(kw_only=True, eq=False)
class ObservableFact(Fact, ABC):
    """
    A fact whose truth can also be read on every tick from the state of the world, as
    the observation of a statechart node.
    """

    @abstractmethod
    def build_observation(self, *, context: StatechartContext) -> sm.Scalar:
        """
        :param context: The context of the statechart the observation is read in.
        :return: A trinary expression that is true only where the fact is true, false
            only where it is false, and unknown where the state alone cannot tell.
        """
