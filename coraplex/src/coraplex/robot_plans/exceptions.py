"""
Exceptions raised by what robot plans reason about.
"""

from __future__ import annotations

from dataclasses import dataclass

from typing_extensions import TYPE_CHECKING

from krrood.exceptions import DataclassException

if TYPE_CHECKING:
    from coraplex.robot_plans.holding import Holding
    from semantic_digital_twin.robots.robot_parts import EndEffector

# %% holding


@dataclass(kw_only=True)
class HoldingNeedsAContext(DataclassException):
    """
    Raised when a :class:`~coraplex.robot_plans.holding.Holding` is evaluated on its
    own, although which evidence of holding counts depends on what runs the plan.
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
