"""
Whether an end effector holds a body, judged with the evidence the executor running the
plan can see.
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass

from coraplex.plans.contracts import Fact
from coraplex.robot_plans.exceptions import (
    EndEffectorHasNoFingers,
    HoldingNeedsAContext,
)
from cramph.context import ContextExtension, StatechartContext
from krrood.entity_query_language.predicate import Triple
from semantic_digital_twin.reasoning.predicates import InContactWith
from semantic_digital_twin.robots.robot_part_mixins import HasFingers
from semantic_digital_twin.robots.robot_parts import EndEffector
from semantic_digital_twin.world_description.world_entity import Body

# %% the fact


@dataclass(kw_only=True, unsafe_hash=True)
class Holding(Fact, Triple[EndEffector, Body]):
    """
    Whether an end effector holds a body, so the body moves with it.

    Which evidence counts depends on how the executor moves the fingers, so the
    :class:`HoldingReasoning` of the context decides it.
    """

    end_effector: EndEffector
    """
    The end effector that holds.
    """

    body: Body
    """
    The body that is held.
    """

    @property
    def subject(self) -> EndEffector:
        return self.end_effector

    @property
    def object(self) -> Body:
        return self.body

    def is_true(self, *, context: StatechartContext) -> bool:
        """
        Differs from :meth:`Fact.is_true` in asking the :class:`HoldingReasoning` of
        `context`.
        """
        return context.require_extension(extension_type=HoldingReasoning).is_holding(
            fact=self
        )

    def __call__(self) -> bool:
        """
        :raises HoldingNeedsAContext: Always, since the evidence depends on the
            executor; see :meth:`is_true`.
        """
        raise HoldingNeedsAContext(fact=self)


# %% judging it


@dataclass(kw_only=True)
class HoldingReasoning(ContextExtension, ABC):
    """
    Decides :class:`Holding` facts with the evidence of holding that the executor of the
    statechart can see.
    """

    @abstractmethod
    def is_holding(self, *, fact: Holding) -> bool:
        """
        :param fact: The fact to decide.
        :return: Whether the end effector of `fact` holds its body.
        """


@dataclass(kw_only=True)
class ContactOnEveryFinger(HoldingReasoning):
    """
    Judges an end effector to hold a body when every one of its fingers touches it with
    a part that has collision geometry.

    Suited to executors whose fingers pass through bodies, as a kinematic simulation's
    do, where a grasp beside the body leaves at least one finger clear of it.
    """

    maximum_distance: float = 0.001
    """
    How close a finger has to come to the body to touch it, in metres.
    """

    def is_holding(self, *, fact: Holding) -> bool:
        """
        :raises EndEffectorHasNoFingers: If the end effector of `fact` has no fingers.
        """
        end_effector = fact.end_effector
        if not isinstance(end_effector, HasFingers):
            raise EndEffectorHasNoFingers(end_effector=end_effector)
        return all(
            any(
                InContactWith(
                    body1=part, body2=fact.body, maximum_distance=self.maximum_distance
                )()
                for part in finger.bodies_with_collision
            )
            for finger in end_effector.fingers
        )
