"""
Tests of opening and closing containers, such as drawers, by their handles.
"""

from __future__ import annotations

from enum import StrEnum

import numpy as np
import pytest

from coraplex.facts.opened import Opened
from coraplex.plans.contracts import BecomesFalse, BecomesTrue, ContractChecking
from coraplex.robot_plans.actions.core.container import CloseAction, OpenAction
from coraplex.robot_plans.actions.core.navigation import NavigateAction
from coraplex.robot_plans.actions.core.robot_body import (
    MoveTorsoAction,
    ParkArmsAction,
)
from cramph.composites import Sequence
from cramph.context import StatechartContext
from cramph.node import StatechartNode
from giskardpy.motion_statechart.tasks.gripper import MoveGripper
from giskardpy.motion_statechart.tasks.cartesian_tasks import CartesianPose
from semantic_digital_twin.datastructures.definitions import GripperState, TorsoState
from semantic_digital_twin.grasping.grasp_candidates import GraspCandidate
from semantic_digital_twin.semantic_annotations.semantic_annotations import Handle
from krrood_spatial_math.spatial_types import (
    Point3Dimensional,
    Pose3Dimensional,
    Quaternion,
    RotationMatrix,
    Vector3Dimensional,
)
from krrood_spatial_math.spatial_types_2_dimensional import Pose2Dimensional
from semantic_digital_twin.world_description.connections import ActiveConnection1DOF
from .conftest import left_or_only_arm
from ..plan_running import run_plan, simulated_executor, statechart_of

# %% fixtures


class ApartmentBody(StrEnum):
    """
    The apartment's own bodies the tests act on.
    """

    DRAWER_HANDLE = "handle_cab10_m"
    """
    The handle of the apartment's middle cabinet drawer.
    """

    DRAWER = "cabinet10_drawer_middle"
    """
    The middle cabinet drawer the handle pulls out.
    """


@pytest.fixture
def pr2_at_drawer(pr2_apartment_context):
    """
    A PR2 in the apartment, with the drawer handle it works on annotated as such.
    """
    world, robot, extensions = pr2_apartment_context
    body = world.get_body_by_name(name=ApartmentBody.DRAWER_HANDLE)
    annotated = [
        handle
        for handle in world.get_semantic_annotations_by_type(
            semantic_annotation_type=Handle
        )
        if handle.root is body
    ]
    if not annotated:
        with world.modify_world():
            world.add_semantic_annotation_recursively(
                semantic_annotation=(handle := Handle(root=body))
            )
        annotated = [handle]
    return world, robot, extensions, annotated[0]


def goals_of(step: StatechartNode) -> list[StatechartNode]:
    """
    :param step: A step of an expanded action.
    :return: The step and every node below it.
    """
    return [step, *step.descendants]


# %% backing off the handle


@pytest.mark.parametrize("action_type", [OpenAction, CloseAction])
def test_gripper_backs_off_the_handle_after_letting_go(pr2_at_drawer, action_type):
    """
    The gripper still straddles the handle once it opens, so the action ends by
    clearing it along the direction it approached from.
    """
    world, robot, extensions, handle = pr2_at_drawer
    arm = left_or_only_arm(robot)
    grasp = GraspCandidate.from_body_origin(graspable=handle)
    action = action_type(grasp_candidate=grasp, arm=arm)
    statechart_of(simulated_executor(extensions), action)

    *_, letting_go, back_off = action.nodes

    assert [
        node.width for node in goals_of(letting_go) if isinstance(node, MoveGripper)
    ] == [arm.end_effector.separation_in(state_type=GripperState.OPEN)]
    [back_off_goal] = [
        node for node in goals_of(back_off) if isinstance(node, CartesianPose)
    ]
    np.testing.assert_allclose(
        back_off_goal.goal_pose.to_np(),
        action.back_off_pose(
            grasp_pose=grasp.grasp_pose, end_effector=arm.end_effector
        ).to_np(),
        atol=1e-9,
    )


def test_back_off_pose_clears_the_grasp_by_the_release_clearance(pr2_at_drawer):
    """
    The gripper backs straight out along the way it came in, by the clearance it is
    given and no further.
    """
    world, robot, extensions, handle = pr2_at_drawer
    end_effector = left_or_only_arm(robot).end_effector
    action = OpenAction(
        grasp_candidate=GraspCandidate.from_body_origin(graspable=handle),
        arm=left_or_only_arm(robot),
    )
    grasp_pose = Pose3Dimensional(reference_frame=handle.root)

    tool_goal = end_effector.tool_frame_goal_for_grasp(grasp_pose=grasp_pose)
    back_off = action.back_off_pose(grasp_pose=grasp_pose, end_effector=end_effector)

    np.testing.assert_allclose(
        back_off.to_np()[:3, :3], tool_goal.to_np()[:3, :3], atol=1e-9
    )
    np.testing.assert_allclose(
        back_off.to_np()[:3, 3] - tool_goal.to_np()[:3, 3],
        -action.release_clearance * np.asarray(grasp_pose.to_np()[:3, 0]),
        atol=1e-9,
    )


def test_back_off_pose_clears_the_drawer_of_a_grasp_from_above(pr2_at_drawer):
    """
    A grasp from above closes with one finger between the handle and the drawer front,
    so the gripper backs off until it is clear of the drawer, and by the release
    clearance beyond its top.
    """
    world, robot, extensions, handle = pr2_at_drawer
    arm = left_or_only_arm(robot)
    world_T_handle = world.transform(
        spatial_object=Pose3Dimensional(reference_frame=handle.root),
        target_frame=world.root,
    )
    downward = Vector3Dimensional(0, 0, -1, reference_frame=world.root)
    pull_axis = Vector3Dimensional(1, 0, 0, reference_frame=world.root)
    grasp_pose = world.transform(
        spatial_object=Pose3Dimensional(
            position=world_T_handle.position,
            orientation=RotationMatrix.from_vectors(x=downward, y=pull_axis).quaternion,
            reference_frame=world.root,
        ),
        target_frame=handle.root,
    )
    action = OpenAction(
        grasp_candidate=GraspCandidate(graspable=handle, grasp_pose=grasp_pose), arm=arm
    )

    tool_goal = world.transform(
        spatial_object=arm.end_effector.tool_frame_goal_for_grasp(
            grasp_pose=grasp_pose
        ),
        target_frame=world.root,
    )
    back_off = world.transform(
        spatial_object=action.back_off_pose(
            grasp_pose=grasp_pose, end_effector=arm.end_effector
        ),
        target_frame=world.root,
    )
    drawer = world.get_body_by_name(name=ApartmentBody.DRAWER)
    drawer_top = (
        drawer.collision.bounding_box_collection_in_frame(reference_frame=world.root)
        .bounding_box()
        .z_interval.upper
    )
    grasp_height = world_T_handle.to_np()[2, 3]

    assert back_off.to_np()[2, 3] - tool_goal.to_np()[2, 3] == pytest.approx(
        drawer_top - grasp_height + action.release_clearance, abs=1e-3
    )


# %% what opening and closing change


def mechanism_of(*, handle: Handle) -> ActiveConnection1DOF:
    """
    :return: The connection the container of `handle` moves along.
    """
    return handle.root.get_first_parent_connection_of_type(
        connection_type=ActiveConnection1DOF
    )


def position_at(*, mechanism: ActiveConnection1DOF, fraction: float) -> float:
    """
    :return: The position of `mechanism` that lies `fraction` of its travel from its
        lower limit.
    """
    limits = mechanism.dof.limits
    return limits.lower.position + fraction * (
        limits.upper.position - limits.lower.position
    )


def is_opened(*, world, mechanism: ActiveConnection1DOF) -> bool:
    """
    :return: Whether `mechanism` is opened in the state `world` is in.
    """
    return Opened(mechanism=mechanism).is_true(
        context=StatechartContext.with_extensions(world=world, extensions=[])
    )


def test_a_drawer_pushed_in_is_not_opened(pr2_at_drawer):
    """
    A mechanism that has not moved past the share of its travel an opened one has is
    not opened.
    """
    world, _, _, handle = pr2_at_drawer
    mechanism = mechanism_of(handle=handle)
    mechanism.position = position_at(
        mechanism=mechanism,
        fraction=Opened(mechanism=mechanism).opened_fraction * 0.9,
    )

    assert not is_opened(world=world, mechanism=mechanism)


def test_a_drawer_pulled_out_is_opened(pr2_at_drawer):
    """
    A mechanism that has moved past the share of its travel an opened one has is opened.
    """
    world, _, _, handle = pr2_at_drawer
    mechanism = mechanism_of(handle=handle)
    mechanism.position = position_at(
        mechanism=mechanism,
        fraction=Opened(mechanism=mechanism).opened_fraction * 1.1,
    )

    assert is_opened(world=world, mechanism=mechanism)


def test_opening_and_closing_name_what_they_do_to_the_mechanism(pr2_at_drawer):
    """
    An open makes its mechanism opened, a close makes it not opened.
    """
    _, robot, _, handle = pr2_at_drawer
    mechanism = mechanism_of(handle=handle)
    grasp = GraspCandidate.from_body_origin(graspable=handle)
    arm = left_or_only_arm(robot)

    assert OpenAction(grasp_candidate=grasp, arm=arm).contract.effects == [
        BecomesTrue(fact=Opened(mechanism=mechanism))
    ]
    assert CloseAction(grasp_candidate=grasp, arm=arm).contract.effects == [
        BecomesFalse(fact=Opened(mechanism=mechanism))
    ]


def going_to_the_drawer(*, world, robot) -> list[StatechartNode]:
    """
    :return: The steps that put `robot` in front of the middle drawer of the apartment.
    """
    return [
        MoveTorsoAction(torso_state=TorsoState.HIGH),
        ParkArmsAction(arms=robot.all_arms),
        NavigateAction(
            planar_goal_pose=Pose2Dimensional.from_pose(
                pose=Pose3Dimensional(
                    Point3Dimensional.from_iterable(data=[1.6, 1.9, 0]),
                    Quaternion.from_iterable(data=[0, 0, 0.3, 1]),
                    reference_frame=world.root,
                )
            )
        ),
    ]


def test_an_open_leaves_the_drawer_opened(pr2_at_drawer):
    """
    The drawer ends the open pulled out, which the contract of the open checks.
    """
    world, robot, extensions, handle = pr2_at_drawer
    plan = Sequence(
        nodes=[
            *going_to_the_drawer(world=world, robot=robot),
            OpenAction.from_handle(handle=handle, arm=left_or_only_arm(robot)),
        ]
    )

    run_plan(plan, [*extensions, ContractChecking()])

    assert is_opened(world=world, mechanism=mechanism_of(handle=handle))


def test_a_close_leaves_the_half_open_drawer_not_opened(pr2_at_drawer):
    """
    The drawer ends the close pushed in, which the contract of the close checks.
    """
    world, robot, extensions, handle = pr2_at_drawer
    mechanism = mechanism_of(handle=handle)
    mechanism.position = position_at(mechanism=mechanism, fraction=0.7)
    plan = Sequence(
        nodes=[
            *going_to_the_drawer(world=world, robot=robot),
            CloseAction.from_handle(handle=handle, arm=left_or_only_arm(robot)),
        ]
    )

    run_plan(plan, [*extensions, ContractChecking()])

    assert not is_opened(world=world, mechanism=mechanism)
