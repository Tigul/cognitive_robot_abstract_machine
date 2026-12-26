"""
Whether an end effector holds a body, judged with the evidence the executor running the
plan can see.
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass, field

import krrood.symbolic_math.symbolic_math as sm
from coraplex.facts.base import ObservableFact
from coraplex.facts.exceptions import (
    EndEffectorHasNoFingers,
    EndEffectorHasNoTwoFingers,
)
from coraplex.plans.contracts import FactStaysTrue, FactWatcher
from cramph.context import ContextExtension, StatechartContext
from cramph.node import NodeArtifacts, StatechartNode
from giskardpy.motion_statechart.monitors.grasp_monitors import SeparationThresholds
from cramph.data_types import ObservationStateValue
from krrood_spatial_math.spatial_types import Line3Dimensional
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
class Holding(ObservableFact):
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

    def is_true(self, *, context: StatechartContext) -> bool:
        """
        Differs from :meth:`Fact.is_true` in asking the :class:`HoldingReasoning` of
        `context`.
        """
        return context.require_extension(extension_type=HoldingReasoning).is_holding(
            fact=self, world=context.world
        )

    def create_watcher(self, *, context: StatechartContext) -> StatechartNode:
        """
        Differs from :meth:`WatchableFact.create_watcher` in asking the
        :class:`HoldingReasoning` of `context`.
        """
        return context.require_extension(
            extension_type=HoldingReasoning
        ).create_watcher(fact=self)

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

    def create_watcher(self, *, fact: Holding) -> StatechartNode:
        """
        :param fact: The fact to watch.
        :return: A new node that observes True while `fact` is not seen false and fails
            on the tick it is.
        """
        return FactStaysTrue(fact=fact)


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
    the body is wide and the point halfway between them lies in the body.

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

    grasp_point_margin: float = 0.005
    """
    How far outside the body's bounding box the point halfway between the fingertips may
    lie with the body still between them, in metres.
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
        Observes :meth:`build_observation_at_width` at the width the body has between
        the fingertips when this is called.

        :raises EndEffectorHasNoTwoFingers: If the end effector of `fact` has no two
            fingers.
        """
        self._check_two_fingers(fact=fact)
        return self.build_observation_at_width(
            fact=fact,
            world=world,
            body_width=self.measure_body_width(fact=fact, world=world),
        )

    def create_watcher(self, *, fact: Holding) -> StatechartNode:
        """
        Differs from :meth:`HoldingReasoning.create_watcher` in measuring the body when
        the node starts.

        :raises EndEffectorHasNoTwoFingers: If the end effector of `fact` has no two
            fingers.
        """
        self._check_two_fingers(fact=fact)
        return BodyStaysBetweenFingertips(fact=fact)

    @staticmethod
    def _check_two_fingers(*, fact: Holding) -> None:
        """
        :raises EndEffectorHasNoTwoFingers: If the end effector of `fact` has no two
            fingers.
        """
        if not isinstance(fact.end_effector, HasTwoFingers):
            raise EndEffectorHasNoTwoFingers(end_effector=fact.end_effector)

    def build_observation_at_width(
        self, *, fact: Holding, world: World, body_width: sm.ScalarData
    ) -> sm.Scalar:
        """
        :param fact: The fact to observe, whose end effector has two fingers.
        :param world: The world whose state the observation reads.
        :param body_width: How wide the body is between the fingertips, in metres.
        :return: A trinary expression that is true while the fingertips stand between
            where a miss and a let go would leave them and the body is between them, and
            false otherwise.
        """
        gripper = fact.end_effector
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
        between_fingertips = sm.if_greater(
            self._grasp_point_distance_outside_body(
                fact=fact, gripper=gripper, world=world
            ),
            self.grasp_point_margin,
            sm.Scalar.const_false(),
            sm.Scalar.const_true(),
        )
        return sm.trinary_logic_and(at_body_width, between_fingertips)

    @staticmethod
    def _grasp_point_distance_outside_body(
        *, fact: Holding, gripper: HasTwoFingers, world: World
    ) -> sm.Scalar:
        """
        :return: How far the point halfway between the fingertips lies outside the
            bounding box of the body of `fact` along the axis it is farthest out on, as
            an expression that is negative inside.
        """
        body = fact.body
        box = body.collision.bounding_box_collection_in_frame(
            reference_frame=body
        ).bounding_box()
        body_P_grasp = (
            world.compose_forward_kinematics_expression(
                root=body, tip=gripper.tool_frame
            )
            @ gripper.fingertips.tool_P_grasp_expression
        )
        return sm.max(
            sm.Vector(
                [
                    abs(coordinate - middle) - extent / 2
                    for coordinate, middle, extent in zip(
                        (body_P_grasp.x, body_P_grasp.y, body_P_grasp.z),
                        (float(box.center.x), float(box.center.y), float(box.center.z)),
                        box.dimensions,
                    )
                ]
            )
        )

    @staticmethod
    def measure_body_width(*, fact: Holding, world: World) -> float:
        """
        :param fact: The fact naming the gripper and the body.
        :param world: The world in the state to measure in.
        :return: How wide the body is where the fingertips would close on it now, in
            metres, see :meth:`.ShapeCollection.width_along_line`.
        """
        fingertips = fact.end_effector.fingertips
        body_P_grasp, body_V_closing = (
            world.transform(target_frame=fact.body, spatial_object=measured)
            for measured in (fingertips.tool_P_grasp, fingertips.tool_V_finger_to_thumb)
        )
        return fact.body.collision.width_along_line(
            line=Line3Dimensional(point=body_P_grasp, direction=body_V_closing)
        )


# %% watching it by the fingertips


@dataclass(eq=False, repr=False, kw_only=True)
class BodyStaysBetweenFingertips(FactWatcher):
    """
    A :class:`~coraplex.plans.contracts.FactWatcher` for :class:`Holding`, judging it
    with the :class:`FingertipsAtBodyWidth` of the context and the width the body has
    between the fingertips when the node starts.
    """

    fact: Holding
    """
    The fact that has to stay true while this node runs.
    """

    _body_width: sm.FloatVariable = field(init=False, repr=False)
    """
    How wide the body is between the fingertips, in metres, set when this node starts.
    """

    def set_up(self) -> None:
        """
        Registers the variable the observation is expressed over.
        """
        super().set_up()
        self._body_width = sm.FloatVariable(name=f"{self.name}/body_width")
        self.context.float_variable_data.register_expression(
            expression=self._body_width
        )

    def on_start(self) -> None:
        """
        Measures the body between the fingertips.
        """
        super().on_start()
        self.context.float_variable_data.set_value(
            expression=self._body_width,
            value=FingertipsAtBodyWidth.measure_body_width(
                fact=self.fact, world=self.context.world
            ),
        )

    def build_artifacts(self) -> NodeArtifacts:
        """
        :return: Artifacts observing whether the fingertips hold the body.
        """
        reasoning = self.context.require_extension(extension_type=FingertipsAtBodyWidth)
        return NodeArtifacts(
            observation=reasoning.build_observation_at_width(
                fact=self.fact, world=self.context.world, body_width=self._body_width
            )
        )
