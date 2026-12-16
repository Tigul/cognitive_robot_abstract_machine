"""
Tests for judging that an end effector holds a body by where the fingertips stand: at
the width of the body, which is where they stop on it, and not at the narrower width
they reach on nothing.
"""

from __future__ import annotations

import pytest

from coraplex.facts.holding import (
    ContactOnEveryFinger,
    FingertipsAtBodyWidth,
    Holding,
)
from coraplex.plans.executors import KinematicallySimulatedPlanExecutor
from coraplex.robot_plans.actions.core.pick_up import GraspingAction
from coraplex.robot_plans.actions.core.robot_body import (
    MoveFingersToWidthAction,
    ParkArmsAction,
)
from coraplex.robot_plans.plan_transformations import CloseFingersToObjectWidth
from cramph.composites import Sequence
from cramph.data_types import ObservationStateValue
from giskardpy.motion_statechart.monitors.grasp_monitors import SeparationThresholds
from semantic_digital_twin.robots.robot_part_mixins import HasTwoFingers

from ...plan_running import run_plan, simulated_executor
from ..conftest import physically_simulated_executor
from .test_action_contracts import (
    in_front_of_the_counter,
    milk_and_its_grasp,
)
from .test_plan_transformations import robot_executor

# %% fingertips set to a width


def holding_after_setting_the_fingers_to(*, context, width_beyond_the_milk: float):
    """
    :param context: The apartment context with the PR2 and the milk.
    :param width_beyond_the_milk: How much wider than the milk the fingers of the right
        gripper stand, in metres; negative for narrower.
    :return: The fact that the right gripper holds the milk, the world after the fingers
        were set, and the milk's width between them.
    """
    world, robot, extensions = context
    milk, grasp = milk_and_its_grasp(world=world)
    gripper = robot.right_arm.end_effector
    milk_width = grasp.width_along_closing_axis
    run_plan(
        in_front_of_the_counter(
            robot=robot,
            world=world,
            action=Sequence(
                nodes=[
                    GraspingAction(grasp_candidate=grasp, arm=robot.right_arm),
                    MoveFingersToWidthAction(
                        two_finger_gripper=gripper,
                        width=milk_width + width_beyond_the_milk,
                    ),
                ]
            ),
        ),
        extensions,
    )
    return Holding(end_effector=gripper, body=milk.root), world


def observation_of(*, holding: Holding, world) -> ObservationStateValue:
    """
    :return: What :class:`FingertipsAtBodyWidth` observes of `holding` in the state of
        `world` now.
    """
    [seen] = (
        FingertipsAtBodyWidth().build_observation(fact=holding, world=world).evaluate()
    )
    return seen


# %% what the fingertips tell


def test_fingertips_standing_at_the_width_of_the_milk_hold_it(pr2_apartment_context):
    """
    Fingers stopped by the milk stand as wide as it is between them.
    """
    holding, world = holding_after_setting_the_fingers_to(
        context=pr2_apartment_context, width_beyond_the_milk=0.0
    )

    assert observation_of(holding=holding, world=world) == ObservationStateValue.TRUE
    assert FingertipsAtBodyWidth().is_holding(fact=holding, world=world)


@pytest.mark.parametrize(
    "beyond_threshold, expected",
    [
        (-0.003, ObservationStateValue.FALSE),
        (0.003, ObservationStateValue.TRUE),
    ],
    ids=["just_narrower_than_a_miss_leaves_them", "just_wider_than_a_miss_leaves_them"],
)
def test_fingertips_are_told_from_a_miss_where_the_closing_of_the_squeeze_ends(
    pr2_apartment_context, beyond_threshold, expected
):
    """
    The narrow limit of the hold is the one :class:`SeparationThresholds` gives for
    fingers sent a squeeze past the milk's width.
    """
    squeeze = HasTwoFingers.squeeze
    milk_width = milk_and_its_grasp(world=pr2_apartment_context[0])[
        1
    ].width_along_closing_axis
    thresholds = SeparationThresholds(
        object_width=milk_width, empty_separation=milk_width - 2 * squeeze
    )
    holding, world = holding_after_setting_the_fingers_to(
        context=pr2_apartment_context,
        width_beyond_the_milk=thresholds.missed_below + beyond_threshold - milk_width,
    )

    assert observation_of(holding=holding, world=world) == expected


def test_fingertips_shut_on_nothing_do_not_hold_the_milk(pr2_apartment_context):
    """
    Fingers that reached the width a squeeze sends them to, past the milk, found nothing
    between them.
    """
    squeeze = HasTwoFingers.squeeze
    holding, world = holding_after_setting_the_fingers_to(
        context=pr2_apartment_context, width_beyond_the_milk=-2 * squeeze
    )

    assert observation_of(holding=holding, world=world) == ObservationStateValue.FALSE
    assert not FingertipsAtBodyWidth().is_holding(fact=holding, world=world)


def test_fingertips_opened_past_the_milk_do_not_hold_it(pr2_apartment_context):
    """
    A gripper that let go stands wider than the milk is.
    """
    holding, world = holding_after_setting_the_fingers_to(
        context=pr2_apartment_context, width_beyond_the_milk=0.02
    )

    assert observation_of(holding=holding, world=world) == ObservationStateValue.FALSE
    assert not FingertipsAtBodyWidth().is_holding(fact=holding, world=world)


def test_fingertips_at_the_width_of_the_milk_far_from_it_do_not_hold_it(
    pr2_apartment_context,
):
    """
    A parked gripper that happens to stand as wide as the milk does not hold it.
    """
    world, robot, extensions = pr2_apartment_context
    milk, grasp = milk_and_its_grasp(world=world)
    gripper = robot.right_arm.end_effector
    run_plan(
        in_front_of_the_counter(
            robot=robot,
            world=world,
            action=Sequence(
                nodes=[
                    ParkArmsAction(arms=robot.all_arms),
                    MoveFingersToWidthAction(
                        two_finger_gripper=gripper,
                        width=grasp.width_along_closing_axis,
                    ),
                ]
            ),
        ),
        extensions,
    )

    holding = Holding(end_effector=gripper, body=milk.root)

    assert observation_of(holding=holding, world=world) == ObservationStateValue.FALSE


# %% the executors that judge by the fingertips


def test_a_physical_executor_judges_holding_by_the_fingertips(pr2_apartment_context):
    """
    Where objects push back on the fingers, the fingertips tell a hold from a miss.
    """
    _, _, extensions = pr2_apartment_context

    executor = physically_simulated_executor(extensions)

    assert isinstance(
        executor.context.require_extension(extension_type=FingertipsAtBodyWidth),
        FingertipsAtBodyWidth,
    )


def test_a_real_robot_executor_judges_holding_by_the_fingertips(pr2_apartment_context):
    """
    The real robot's fingers stop on an object as a simulated one's do.
    """
    _, _, extensions = pr2_apartment_context

    executor = robot_executor(extensions)

    assert isinstance(
        executor.context.require_extension(extension_type=FingertipsAtBodyWidth),
        FingertipsAtBodyWidth,
    )


def test_a_kinematic_executor_still_judges_holding_by_contact(pr2_apartment_context):
    """
    Fingers that pass through what they close on say nothing by where they stop.
    """
    _, _, extensions = pr2_apartment_context

    executor = simulated_executor(extensions)

    assert isinstance(executor, KinematicallySimulatedPlanExecutor)
    assert isinstance(
        executor.context.require_extension(extension_type=ContactOnEveryFinger),
        ContactOnEveryFinger,
    )
    assert executor.context.get_extension(extension_type=FingertipsAtBodyWidth) is None


@pytest.mark.parametrize(
    "executor_for", [physically_simulated_executor, robot_executor]
)
def test_the_squeeze_of_the_grippers_closes_every_grasp_that_is_judged_by_the_fingertips(
    pr2_apartment_context, executor_for
):
    """
    The band of widths that tells a hold from a miss is as wide as the squeeze that
    closes the fingers, so an executor that judges by the fingertips closes with the
    squeeze of its grippers.
    """
    _, robot, extensions = pr2_apartment_context

    executor = executor_for(extensions)

    [closing] = [
        adaptation
        for adaptation in executor.plan_adaptations
        if isinstance(adaptation, CloseFingersToObjectWidth)
    ]
    assert closing.squeeze == robot.right_arm.end_effector.squeeze
