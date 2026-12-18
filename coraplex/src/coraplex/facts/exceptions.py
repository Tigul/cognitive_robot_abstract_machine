"""
Exceptions raised while facts are judged.
"""

from __future__ import annotations

from dataclasses import dataclass

from typing_extensions import TYPE_CHECKING

from krrood.exceptions import DataclassException

if TYPE_CHECKING:
    from coraplex.facts.base import Fact
    from semantic_digital_twin.robots.robot_parts import EndEffector

# %% building facts


@dataclass(kw_only=True)
class FactAboutOpenObject(DataclassException):
    """
    Raised when a fact is built from a symbolic expression, such as the root of the
    object of a statement that has several candidates.
    """

    fact_type: type[Fact]
    """
    The type of the fact that was to be built.
    """

    field_name: str
    """
    The field that was given a symbolic expression.
    """

    def error_message(self) -> str:
        return (
            f"{self.fact_type.__name__}.{self.field_name} was given a symbolic "
            f"expression, but a fact states something about one object."
        )

    def suggest_correction(self) -> str:
        return (
            f"State the fact as a statement instead, as in "
            f"a({self.fact_type.__name__})({self.field_name}=...), so every candidate "
            f"gets a fact about its own object."
        )


# %% holding


@dataclass(kw_only=True)
class EndEffectorHasNoFingers(DataclassException):
    """
    Raised when holding is judged by the contact of fingers, for an end effector that
    has none.
    """

    end_effector: EndEffector
    """
    The end effector without fingers.
    """

    def error_message(self) -> str:
        return f"{self.end_effector.name} has no fingers to touch what it holds."

    def suggest_correction(self) -> str:
        return "Judge holding for this end effector with another HoldingReasoning."


@dataclass(kw_only=True)
class EndEffectorHasNoTwoFingers(DataclassException):
    """
    Raised when holding is judged by how far apart two fingertips stand, for an end
    effector that does not close two fingers on what it holds.
    """

    end_effector: EndEffector
    """
    The end effector without two fingers.
    """

    def error_message(self) -> str:
        return (
            f"{self.end_effector.name} does not close two fingertips on what it holds."
        )

    def suggest_correction(self) -> str:
        return "Judge holding for this end effector with another HoldingReasoning."
