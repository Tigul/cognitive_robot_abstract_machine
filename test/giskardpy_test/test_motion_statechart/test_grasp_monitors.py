"""
Tests of watching a two-finger gripper keep an object between its fingertips.
"""

from __future__ import annotations

import numpy as np
import pytest

from cramph.composites import Sequence
from cramph.context import StatechartContext
from cramph.data_types import LifeCycleValue
from cramph.executor import StatechartExecutor
from cramph.monitors import CountTicks
from cramph.statechart import Statechart
from giskardpy.motion_control import MotionControl
from giskardpy.motion_statechart.exceptions import ObjectNotHeldError
from giskardpy.motion_statechart.graph_node import EndMotion
from giskardpy.motion_statechart.monitors.grasp_monitors import (
    HoldingObject,
    StillGrasping,
)
from giskardpy.motion_statechart.tasks.gripper import (
    MoveFingers,
    MoveFingersToJointState,
    MoveGripper,
)
from krrood_spatial_math.spatial_types import (
    HomogeneousTransformationMatrix3Dimensional,
)
from semantic_digital_twin.datastructures.definitions import GripperState
from semantic_digital_twin.datastructures.prefixed_name import PrefixedName
from semantic_digital_twin.robots.pr2 import PR2
from semantic_digital_twin.robots.robot_part_mixins import HasTwoFingers
from semantic_digital_twin.world import World
from semantic_digital_twin.world_description.connections import FixedConnection
from semantic_digital_twin.world_description.geometry import Box, Scale
from semantic_digital_twin.world_description.shape_collection import ShapeCollection
from semantic_digital_twin.world_description.world_entity import Body

# %% helpers


def _left_gripper(world: World) -> HasTwoFingers:
    """
    :return: The end effector of the left arm of the robot in ``world``.
    """
    return world.get_semantic_annotations_by_type(semantic_annotation_type=PR2)[
        0
    ].left_arm.end_effector


def _executor(world: World) -> StatechartExecutor:
    """
    :return: An executor driving the robot in ``world`` kinematically.
    """
    return StatechartExecutor(
        context=StatechartContext(world=world), extensions=[MotionControl()]
    )


def _close_on_then_move(
    gripper: HasTwoFingers, object_width: float, fingers: MoveFingers
) -> StillGrasping:
    """
    Close the fingertips of ``gripper`` on an object ``object_width`` wide, then run
    ``fingers``, while a monitor watches the grasp from the closing on, as if the
    fingers shut fully with nothing between them.

    :return: The monitor, once the fingers reached their goal.
    """
    executor = _executor(gripper._world)
    closing = MoveGripper(two_finger_gripper=gripper, width=object_width)
    motion = Sequence(nodes=[closing, fingers])
    still_grasping = StillGrasping(
        two_finger_gripper=gripper,
        object_width=object_width,
        closing_step=closing,
        empty_separation=gripper.separation_in(state_type=GripperState.CLOSE),
    )
    statechart = Statechart(context=executor.context)
    statechart.add_node(node=motion)
    statechart.add_node(node=still_grasping)
    statechart.add_node(node=still_grasping.holding())
    statechart.add_node(node=still_grasping.cancel_motion())
    statechart.add_node(node=EndMotion.when_true(node=motion))
    executor.compile(statechart=statechart)
    executor.tick_until_end(timeout=1000)
    return still_grasping


def _into_state(
    gripper: HasTwoFingers, state_type: GripperState
) -> MoveFingersToJointState:
    """
    :return: A goal moving the fingers of ``gripper`` into the state of ``state_type``.
    """
    return MoveFingersToJointState(
        goal_state=gripper.get_joint_state_by_type(state_type=state_type)
    )


# %% not holding and releasing the object


def test_fingers_closing_past_the_object_cancel_the_motion_as_not_held(
    pr2_world_state_reset,
) -> None:
    """
    The fingers close on an object, then close fully, which they could not with the
    object between them: they do not hold it.
    """
    gripper = _left_gripper(pr2_world_state_reset)
    object_width = gripper.separation_when_open / 2
    with pytest.raises(ObjectNotHeldError):
        _close_on_then_move(
            gripper, object_width, _into_state(gripper, GripperState.CLOSE)
        )


def test_not_holding_the_object_reports_the_fingertips_near_where_they_stop_empty(
    pr2_world_state_reset,
) -> None:
    gripper = _left_gripper(pr2_world_state_reset)
    object_width = gripper.separation_when_open / 2
    with pytest.raises(ObjectNotHeldError) as raised:
        _close_on_then_move(
            gripper, object_width, _into_state(gripper, GripperState.CLOSE)
        )

    monitor = raised.value.still_grasping
    assert (
        raised.value.fingertip_separation
        < monitor.empty_separation + monitor.separation_margin
    )


def test_fingers_opening_wider_than_the_object_end_the_watch_as_released(
    pr2_world_state_reset,
) -> None:
    """
    The fingers close on an object, then open fully, which lets it go.
    """
    gripper = _left_gripper(pr2_world_state_reset)
    object_width = gripper.separation_when_open / 2
    still_grasping = _close_on_then_move(
        gripper, object_width, _into_state(gripper, GripperState.OPEN)
    )

    assert still_grasping.life_cycle_state == LifeCycleValue.SUCCEEDED


def test_fingers_keeping_the_objects_width_raise_no_alarm(
    pr2_world_state_reset,
) -> None:
    """
    The fingers stay closed on the object, neither past it nor opened.
    """
    gripper = _left_gripper(pr2_world_state_reset)
    object_width = gripper.separation_when_open / 2
    still_grasping = _close_on_then_move(
        gripper,
        object_width,
        MoveGripper(two_finger_gripper=gripper, width=object_width),
    )

    assert still_grasping.life_cycle_state == LifeCycleValue.RUNNING


def test_fingers_curling_further_around_a_held_object_raise_no_alarm(
    pr2_world_state_reset,
) -> None:
    """
    Fingers that slip further around an object they still hold close past its width, but
    stay well clear of where they stop with nothing between them.
    """
    gripper = _left_gripper(pr2_world_state_reset)
    object_width = gripper.separation_when_open / 2
    empty_separation = gripper.separation_in(state_type=GripperState.CLOSE)
    curled = empty_separation + 0.4 * (object_width - empty_separation)

    still_grasping = _close_on_then_move(
        gripper, object_width, MoveGripper(two_finger_gripper=gripper, width=curled)
    )

    assert still_grasping.life_cycle_state == LifeCycleValue.RUNNING


# %% objects that end up narrower between the fingertips than planned


PLANNED_WIDTH = 0.045
"""
How wide the object was between the fingertips when its grasp was planned, in metres.
"""

EMPTY_SEPARATION = 0.035
"""
Where the fingers are sent, a squeeze of 5 mm per finger past the planned width.
"""


def _box_between_fingertips(gripper: HasTwoFingers, width: float) -> Body:
    """
    :return: A box in the world of ``gripper``, ``width`` wide along the axis its
        fingers close along and centred where its fingertips meet.
    """
    world = gripper._world
    fingertips = gripper.fingertips
    grasp_point = fingertips.tool_P_grasp
    extents = np.abs(fingertips.closing_axis.to_np()[:3]) * (width - 0.1) + 0.1
    box = Body(
        name=PrefixedName(name="box_between_fingertips"),
        collision=ShapeCollection(
            shapes=[Box(scale=Scale(x=extents[0], y=extents[1], z=extents[2]))]
        ),
    )
    with world.modify_world():
        world.add_connection(
            connection=FixedConnection(
                parent=gripper.tool_frame,
                child=box,
                parent_T_connection_expression=(
                    HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
                        x=float(grasp_point.x),
                        y=float(grasp_point.y),
                        z=float(grasp_point.z),
                        reference_frame=gripper.tool_frame,
                    )
                ),
            )
        )
    return box


def _watch_fingers_stopping_on(
    gripper: HasTwoFingers, box_width: float, stopping_at: float
) -> StillGrasping:
    """
    Close the fingertips of ``gripper`` until they stand ``stopping_at`` apart around a
    box ``box_width`` wide, watching the grasp planned for :data:`PLANNED_WIDTH`.

    :return: The monitor, a few ticks after the fingers stopped.
    """
    box = _box_between_fingertips(gripper, box_width)
    executor = _executor(gripper._world)
    closing = MoveGripper(
        two_finger_gripper=gripper, width=stopping_at, threshold=0.0001
    )
    motion = Sequence(nodes=[closing, CountTicks(ticks=5)])
    still_grasping = StillGrasping(
        two_finger_gripper=gripper,
        object_width=PLANNED_WIDTH,
        grasped_body=box,
        closing_step=closing,
        empty_separation=EMPTY_SEPARATION,
    )
    statechart = Statechart(context=executor.context)
    statechart.add_nodes(
        nodes=[
            motion,
            still_grasping,
            still_grasping.holding(),
            still_grasping.cancel_motion(),
            EndMotion.when_true(node=motion),
        ]
    )
    executor.compile(statechart=statechart)
    executor.tick_until_end(timeout=1000)
    return still_grasping


def test_an_object_that_turned_narrower_between_the_fingertips_is_held(
    pr2_world_copy,
) -> None:
    """
    The pads turned the box square to them, so they stop on it narrower than a miss
    would be told from the planned width.
    """
    still_grasping = _watch_fingers_stopping_on(
        _left_gripper(pr2_world_copy), box_width=0.038, stopping_at=0.037
    )

    assert (
        still_grasping.life_cycle_state,
        _holding_of(still_grasping).life_cycle_state,
    ) == (LifeCycleValue.RUNNING, LifeCycleValue.SUCCEEDED)


def test_a_miss_is_told_from_the_width_the_object_has_between_the_fingertips(
    pr2_world_copy,
) -> None:
    """
    Fingers that reach where they were sent did not stop on the narrower box either.
    """
    with pytest.raises(ObjectNotHeldError) as raised:
        _watch_fingers_stopping_on(
            _left_gripper(pr2_world_copy),
            box_width=0.038,
            stopping_at=EMPTY_SEPARATION,
        )

    assert raised.value.object_width == pytest.approx(0.038)


@pytest.mark.parametrize(
    "box_width",
    [EMPTY_SEPARATION - 0.01, PLANNED_WIDTH + 0.02],
    ids=["narrower_than_the_fingers_were_sent", "wider_than_planned"],
)
def test_a_width_the_fingers_cannot_have_stopped_on_leaves_the_planned_one(
    pr2_world_copy, box_width
) -> None:
    with pytest.raises(ObjectNotHeldError) as raised:
        _watch_fingers_stopping_on(
            _left_gripper(pr2_world_copy),
            box_width=box_width,
            stopping_at=EMPTY_SEPARATION,
        )

    assert raised.value.object_width == PLANNED_WIDTH


# %% where the fingers stop with nothing between them


def test_a_closing_goal_sends_empty_fingers_to_its_width(pr2_world_state_reset) -> None:
    gripper = _left_gripper(pr2_world_state_reset)
    object_width = gripper.separation_when_open / 2
    closing = MoveGripper(two_finger_gripper=gripper, width=object_width / 2)

    still_grasping = StillGrasping.from_closing_step(
        two_finger_gripper=gripper, object_width=object_width, closing_step=closing
    )

    assert (
        still_grasping.empty_separation,
        still_grasping.tells_holding_from_missing,
    ) == (closing.width, True)


def test_a_closing_without_a_width_goal_shuts_the_fingers_fully(
    pr2_world_state_reset,
) -> None:
    gripper = _left_gripper(pr2_world_state_reset)

    still_grasping = StillGrasping.from_closing_step(
        two_finger_gripper=gripper,
        object_width=gripper.separation_when_open / 2,
        closing_step=_into_state(gripper, GripperState.CLOSE),
    )

    assert still_grasping.empty_separation == gripper.separation_in(
        state_type=GripperState.CLOSE
    )


def test_fingers_sent_to_the_objects_width_cannot_tell_holding_from_missing(
    pr2_world_state_reset,
) -> None:
    gripper = _left_gripper(pr2_world_state_reset)
    object_width = gripper.separation_when_open / 2

    still_grasping = StillGrasping.from_closing_step(
        two_finger_gripper=gripper,
        object_width=object_width,
        closing_step=MoveGripper(two_finger_gripper=gripper, width=object_width),
    )

    assert not still_grasping.tells_holding_from_missing


# %% whether the fingers ever held the object


def _holding_of(still_grasping: StillGrasping) -> HoldingObject:
    """
    :return: The holding monitor of ``still_grasping`` in its statechart.
    """
    [holding] = [
        node
        for node in still_grasping.statechart.nodes
        if isinstance(node, HoldingObject)
    ]
    return holding


def test_fingers_kept_at_the_objects_width_held_it(pr2_world_state_reset) -> None:
    gripper = _left_gripper(pr2_world_state_reset)
    object_width = gripper.separation_when_open / 2

    still_grasping = _close_on_then_move(
        gripper,
        object_width,
        MoveGripper(two_finger_gripper=gripper, width=object_width),
    )

    assert _holding_of(still_grasping).life_cycle_state == LifeCycleValue.SUCCEEDED
