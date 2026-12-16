"""
Whether an end effector holds a body, judged with the evidence the executor running the
plan can see.
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass

import krrood.symbolic_math.symbolic_math as sm
from coraplex.facts.base import ObservableFact
from coraplex.facts.exceptions import (
    EndEffectorHasNoFingers,
    EndEffectorHasNoTwoFingers,
    HoldingNeedsAContext,
)
from cramph.context import ContextExtension, StatechartContext
from giskardpy.motion_statechart.monitors.grasp_monitors import SeparationThresholds
from krrood.entity_query_language.predicate import Triple
from cramph.data_types import ObservationStateValue
from semantic_digital_twin.datastructures.definitions import GripperState
from semantic_digital_twin.reasoning.predicates import InContactWith
from semantic_digital_twin.robots.robot_part_mixins import HasFingers, HasTwoFingers
from semantic_digital_twin.robots.robot_parts import EndEffector
from semantic_digital_twin.world import World
from semantic_digital_twin.world_description.shape_collection import (
    BoundingBoxCollection,
)
from semantic_digital_twin.world_description.world_entity import Body

# %% the fact


@dataclass(kw_only=True, unsafe_hash=True)
class Holding(ObservableFact, Triple[EndEffector, Body]):
    """
    Whether an end effector holds a body, so the body moves with it.

    Which evidence counts depends on how the executor moves the fingers, so the
    :class:`HoldingReasoning` of the context decides it, both for :meth:`is_true` and
    for the observation of every tick.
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
            fact=self, world=context.world
        )

    def build_observation(self, *, context: StatechartContext) -> sm.Scalar:
        """
        Differs from :meth:`ObservableFact.build_observation` in asking the
        :class:`HoldingReasoning` of `context`.
        """
        return context.require_extension(
            extension_type=HoldingReasoning
        ).build_observation(fact=self, world=context.world)

    def build_body_in_reach(self, *, world: World) -> sm.Scalar:
        """
        :param world: The world whose state the observation reads.
        :return: An expression that is false once the body is too far from the tool frame
            for the hand to touch it, and unknown otherwise, since geometry alone never
            shows a hold.
        """
        tool_frame = self.end_effector.tool_frame
        distance = world.compose_forward_kinematics_expression(
            root=tool_frame, tip=self.body
        ).position.norm()
        # How far the hand's own bodies reach from its tool frame, leaving out what
        # hangs below it, and the body from its origin, as they are when it is built.
        held_bodies = self.end_effector.held_bodies
        hand_reach = (
            BoundingBoxCollection.merge_all(
                collections=(
                    hand_body.collision.bounding_box_collection_in_frame(
                        reference_frame=tool_frame
                    )
                    for hand_body in self.end_effector.bodies_with_collision
                    if hand_body not in held_bodies
                ),
                reference_frame=tool_frame,
            )
            .bounding_box()
            .to_array_bounds()
            .enclosing_radius
        )
        body_reach = (
            self.body.collision.bounding_box_collection_in_frame(
                reference_frame=self.body
            )
            .bounding_box()
            .to_array_bounds()
            .enclosing_radius
        )
        return sm.if_greater(
            distance,
            hand_reach + body_reach,
            sm.Scalar.const_false(),
            sm.Scalar.const_trinary_unknown(),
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
    def is_holding(self, *, fact: Holding, world: World) -> bool:
        """
        :param fact: The fact to decide.
        :param world: The world in the state the fact is decided in.
        :return: Whether the end effector of `fact` holds its body.
        """

    @abstractmethod
    def build_observation(self, *, fact: Holding, world: World) -> sm.Scalar:
        """
        :param fact: The fact to observe.
        :param world: The world whose state the observation reads.
        :return: A trinary expression that is true only where the end effector of `fact`
            holds its body, false only where it does not, and unknown where this
            evidence cannot tell.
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

    def is_holding(self, *, fact: Holding, world: World) -> bool:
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

    def build_observation(self, *, fact: Holding, world: World) -> sm.Scalar:
        """
        Observes false once the body is out of the hand's reach, and unknown otherwise,
        since contact of the fingers is not read from the state of the world on every
        tick.
        """
        return fact.build_body_in_reach(world=world)


@dataclass(kw_only=True)
class FingertipsAtBodyWidth(HoldingReasoning):
    """
    Judges a two-finger gripper to hold a body when its fingertips stand as far apart as
    the body is wide and the body is within the hand's reach.

    Suited to executors whose fingers stop on what they close on and are sent a squeeze
    past its width, so fingertips closed on nothing stand narrower, as
    :class:`~giskardpy.motion_statechart.monitors.grasp_monitors.StillGrasping` reads.
    """

    separation_margin_fraction: float = SeparationThresholds.margin_fraction
    """
    The fraction of the gap between a miss and a hold that the fingertips may stand off
    the thresholds before they tell either, see :attr:`~giskardpy.motion_statechart.moni
    tors.grasp_monitors.SeparationThresholds.margin_fraction`.
    """

    def is_holding(self, *, fact: Holding, world: World) -> bool:
        """
        :raises EndEffectorHasNoTwoFingers: If the end effector of `fact` has no two
            fingers.
        """
        [seen] = self.build_observation(fact=fact, world=world).evaluate()
        return seen == ObservationStateValue.TRUE

    def build_observation(self, *, fact: Holding, world: World) -> sm.Scalar:
        """
        Observes true while the fingertips stand between where a miss and a let go would
        leave them and the body is within the hand's reach, and false otherwise.

        :raises EndEffectorHasNoTwoFingers: If the end effector of `fact` has no two
            fingers.
        """
        gripper = fact.end_effector
        if not isinstance(gripper, HasTwoFingers):
            raise EndEffectorHasNoTwoFingers(end_effector=gripper)
        body_width = self._body_width_between_fingertips(
            fact=fact, gripper=gripper, world=world
        )
        thresholds = SeparationThresholds(
            object_width=body_width,
            empty_separation=sm.max(
                body_width - 2 * gripper.squeeze,
                gripper.separation_in(state_type=GripperState.CLOSE),
            ),
            margin_fraction=self.separation_margin_fraction,
        )
        separation = gripper.fingertips.separation_expression
        at_body_width = sm.if_less(
            separation,
            thresholds.missed_below,
            sm.Scalar.const_false(),
            sm.if_greater(
                separation,
                thresholds.let_go_above,
                sm.Scalar.const_false(),
                sm.Scalar.const_true(),
            ),
        )
        in_reach = sm.if_greater(
            fact.build_body_in_reach(world=world),
            sm.Scalar.const_false(),
            sm.Scalar.const_true(),
            sm.Scalar.const_false(),
        )
        return sm.trinary_logic_and(at_body_width, in_reach)

    @staticmethod
    def _body_width_between_fingertips(
        *, fact: Holding, gripper: HasTwoFingers, world: World
    ) -> sm.Scalar:
        """
        :return: How wide the body of `fact` is along the axis the fingers of `gripper`
            close along, as an expression of where the body stands relative to the
            gripper.
        """
        body = fact.body
        extents = (
            body.collision.bounding_box_collection_in_frame(reference_frame=body)
            .bounding_box()
            .dimensions
        )
        body_V_closing = (
            world.compose_forward_kinematics_expression(
                root=body, tip=gripper.tool_frame
            )
            @ gripper.fingertips.tool_V_finger_to_thumb
        )
        return sm.sum(
            *(
                abs(axis) * extent
                for axis, extent in zip(
                    (body_V_closing.x, body_V_closing.y, body_V_closing.z), extents
                )
            )
        )
