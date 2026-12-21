"""
Tests of what driving the robot's base to a pose changes.
"""

from __future__ import annotations

import pytest

from krrood.entity_query_language.factories import a, variable_from

from coraplex.facts.robot_at import RobotAt
from coraplex.plans.contracts import (
    AddEffect,
    BecomesTrue,
    Contract,
    ContractChecking,
    RemoveEffect,
)
from coraplex.plans.failures import EffectNotAchieved
from coraplex.robot_plans.actions.core.navigation import (
    NavigateAction,
    PathPlanningNavigateAction,
)
from cramph.composites import Sequence
from cramph.context import StatechartContext
from krrood_spatial_math.spatial_types_2_dimensional import Pose2Dimensional
from ..plan_running import run_plan

# %% fixtures


def standing_pose(*, robot) -> Pose2Dimensional:
    """
    :return: The pose on the floor that the base of `robot` stands at now.
    """
    base = robot.mobile_base.drive.child.global_pose
    return Pose2Dimensional.from_xy_yaw(
        x=float(base.x),
        y=float(base.y),
        yaw=float(base.yaw),
        reference_frame=robot._world.root,
    )


def moved_by(
    *, pose: Pose2Dimensional, x: float = 0, yaw: float = 0
) -> Pose2Dimensional:
    """
    :return: `pose` shifted along the x-axis of its frame by `x` and turned by `yaw`.
    """
    return Pose2Dimensional.from_xy_yaw(
        x=float(pose.x) + x,
        y=float(pose.y),
        yaw=float(pose.yaw) + yaw,
        reference_frame=pose.reference_frame,
    )


def is_at(*, pose: Pose2Dimensional, threshold: float, world, extensions) -> bool:
    """
    :return: Whether the robot of `extensions` counts as at `pose` in `world`.
    """
    return RobotAt(base_pose=pose, arrival_threshold=threshold).is_true(
        context=StatechartContext.with_extensions(world=world, extensions=extensions)
    )


# %% where the robot counts as at a pose

THRESHOLD = 0.05
"""
How close the base has to be to a pose, in meters and in radians, to count as there.
"""


def test_a_robot_standing_at_a_pose_is_at_it(pr2_apartment_context):
    world, robot, extensions = pr2_apartment_context

    assert is_at(
        pose=standing_pose(robot=robot),
        threshold=THRESHOLD,
        world=world,
        extensions=extensions,
    )


def test_a_robot_farther_than_the_threshold_from_a_pose_is_not_at_it(
    pr2_apartment_context,
):
    world, robot, extensions = pr2_apartment_context

    assert not is_at(
        pose=moved_by(pose=standing_pose(robot=robot), x=2 * THRESHOLD),
        threshold=THRESHOLD,
        world=world,
        extensions=extensions,
    )


def test_a_robot_facing_further_than_the_threshold_from_a_pose_is_not_at_it(
    pr2_apartment_context,
):
    world, robot, extensions = pr2_apartment_context

    assert not is_at(
        pose=moved_by(pose=standing_pose(robot=robot), yaw=2 * THRESHOLD),
        threshold=THRESHOLD,
        world=world,
        extensions=extensions,
    )


# %% what driving changes


def test_driving_names_the_robot_at_its_goal_as_its_effect(pr2_apartment_context):
    world, robot, extensions = pr2_apartment_context
    goal = moved_by(pose=standing_pose(robot=robot), x=1)

    for action in [
        NavigateAction(planar_goal_pose=goal),
        PathPlanningNavigateAction(planar_goal_pose=goal),
    ]:
        assert action.contract == Contract(
            effects=[
                BecomesTrue(
                    fact=RobotAt(base_pose=goal, arrival_threshold=action.threshold)
                )
            ]
        )


def test_a_drive_leaves_the_robot_at_its_goal(pr2_apartment_context):
    world, robot, extensions = pr2_apartment_context
    goal = moved_by(pose=standing_pose(robot=robot), x=1)
    action = NavigateAction(planar_goal_pose=goal)

    run_plan(action, [*extensions, ContractChecking()])

    assert is_at(
        pose=goal, threshold=action.threshold, world=world, extensions=extensions
    )


def test_a_drive_that_is_to_end_elsewhere_than_it_does_fails_its_contract(
    pr2_apartment_context,
):
    world, robot, extensions = pr2_apartment_context
    goal = moved_by(pose=standing_pose(robot=robot), x=1)
    action = NavigateAction(planar_goal_pose=goal)
    elsewhere = AddEffect(
        effect=BecomesTrue(
            fact=RobotAt(
                base_pose=moved_by(pose=goal, x=1), arrival_threshold=action.threshold
            )
        )
    )
    action.contract_edits = [elsewhere]

    with pytest.raises(EffectNotAchieved):
        run_plan(action, [*extensions, ContractChecking()])


def test_a_drive_that_is_not_to_end_at_its_goal_can_drop_that_effect(
    pr2_apartment_context,
):
    world, robot, extensions = pr2_apartment_context
    goal = moved_by(pose=standing_pose(robot=robot), x=1)
    threshold = NavigateAction(planar_goal_pose=goal).threshold
    drive = a(NavigateAction)(
        planar_goal_pose=variable_from([goal]),
        contract_edits=[
            RemoveEffect(
                effect=BecomesTrue(
                    fact=RobotAt(base_pose=goal, arrival_threshold=threshold)
                )
            )
        ],
    )

    plan = Sequence(nodes=[drive])

    run_plan(plan, [*extensions, ContractChecking()])

    [driven] = [node for node in plan.descendants if isinstance(node, NavigateAction)]
    assert driven.contract == Contract()


def test_drives_to_poses_relative_to_the_robot_end_where_each_one_started_from(
    pr2_apartment_context,
):
    world, robot, extensions = pr2_apartment_context
    start = standing_pose(robot=robot)
    ahead = Pose2Dimensional.from_xy_yaw(x=0.5, y=0, yaw=0, reference_frame=robot.root)
    plan = Sequence(
        nodes=[
            NavigateAction(planar_goal_pose=ahead),
            NavigateAction(planar_goal_pose=ahead),
        ]
    )

    run_plan(plan, [*extensions, ContractChecking()])

    assert is_at(
        pose=moved_by(pose=start, x=1.0),
        threshold=THRESHOLD,
        world=world,
        extensions=extensions,
    )
