"""
Exceptions raised while facts are judged.
"""

from __future__ import annotations

from dataclasses import dataclass

from typing_extensions import TYPE_CHECKING

from krrood.exceptions import DataclassException

if TYPE_CHECKING:
    from coraplex.facts.holding import Holding
    from semantic_digital_twin.robots.robot_parts import EndEffector

# %% holding


@dataclass(kw_only=True)
class HoldingNeedsAContext(DataclassException):
    """
    Raised when a :class:`~coraplex.facts.holding.Holding` is evaluated on its own,
    although which evidence of holding counts depends on what runs the plan.
    """

    fact: Holding
    """
    The fact that was evaluated.
    """

    def error_message(self) -> str:
        return (
            f"Whether {self.fact.end_effector.name} holds {self.fact.body.name} "
            f"depends on the executor, so it cannot be evaluated on its own."
        )

    def suggest_correction(self) -> str:
        return (
            "Call is_true with the context of the statechart, whose HoldingReasoning "
            "decides it."
        )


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
