"""
Tests for the contracts of actions: the facts that must hold before an action starts and
the facts it changes, checked while candidates are tried.
"""

from __future__ import annotations

import inspect
from copy import deepcopy
from dataclasses import dataclass

import pytest

from coraplex.facts.base import EnforceableFact, Fact, RobotStateFact
from coraplex.plans.contracts import (
    Contract,
    AddEffect,
    BecomesFalse,
    BecomesTrue,
    ContractChecking,
    ContractEdit,
    EnforcedFactStaysTrue,
    FactWatcher,
    MaintainFact,
    RemoveEffect,
    FactHistory,
    FactStaysTrue,
    FactTimeline,
    TruthChange,
)
from coraplex.plans.exceptions import EffectNotInContract
from coraplex.plans.failures import (
    EffectNotAchieved,
    FactBecameFalse,
    PreconditionNotMet,
)
from coraplex.robot_plans.actions.composite.tool_based import (
    MixingAction,
    PouringAction,
    WipingAction,
)
from coraplex.robot_plans.actions.composite.facing import FaceAndLookAtAction
from coraplex.robot_plans.actions.composite.transporting import PickAndPlaceAction
from coraplex.robot_plans.actions.core.navigation import (
    FaceAtAction,
    LookAtAction,
    NavigateAction,
)
from coraplex.robot_plans.actions.core.pick_up import GraspingAction, PickUpAction
from coraplex.robot_plans.actions.core.placing import PlaceAction
from coraplex.robot_plans.actions.core.robot_body import ParkArmsAction
from coraplex.robot_plans.contracts import UsesHeldTool
from coraplex.facts.exceptions import FactAboutOpenObject
from coraplex.facts.held_upright import HeldUpright
from coraplex.facts.holding import ContactOnEveryFinger, Holding
from coraplex.facts.robot_at import RobotAt, RobotFacing
from coraplex.facts.supported import Supported
from cramph.composites import Parallel, Sequence
from giskardpy.motion_statechart.tasks.pointing import Pointing
from cramph.context import MissingContextExtensionError, StatechartContext
from cramph.data_types import ObservationStateValue
from cramph.data_types import LifeCycleValue
from cramph.exceptions import MissingContextExtensionError
from cramph.monitors import CountTicks
from cramph.executor import StatechartExecutor
from cramph.node import EndedByOwner, EndStatechart, StatechartNode
from cramph.statechart import Statechart
from cramph.world_modification_nodes import MoveBranch
from krrood.entity_query_language.factories import a, an, variable_from
from krrood.parametrization.parameterizer import UnderspecifiedParameters
from krrood.utils import recursive_subclasses
from krrood_spatial_math.spatial_types import Pose3Dimensional
from krrood_spatial_math.spatial_types_2_dimensional import Pose2Dimensional
from semantic_digital_twin.grasping.grasp_candidates import GraspCandidate
from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    Milk,
    PouringCup,
    Sponge,
    Whisk,
)
from semantic_digital_twin.world_description.world_entity import Body

from ...plan_running import (
    context_of as context_of_extensions,
    run_plan,
    simulated_executor,
    statechart_of,
)
from ...statechart_json_round_trip import StatechartSentThroughJSON
from ..conftest import expand
from ..test_tool_based_actions import _add_box_body, _attach_box_to_gripper

# %% grasps of the milk on the counter


def moved_pose(
    *, pose: Pose3Dimensional, along_y: float = 0.0, along_z: float = 0.0
) -> Pose3Dimensional:
    """
    :param pose: The pose to move.
    :param along_y: How far to move it along the y-axis of its frame, in metres.
    :param along_z: How far to move it along the z-axis of its frame, in metres.
    :return: A copy of `pose`, moved by those distances.
    """
    moved = Pose3Dimensional(
        position=pose.position,
        orientation=pose.orientation,
        reference_frame=pose.reference_frame,
    )
    moved.y = float(pose.y) + along_y
    moved.z = float(pose.z) + along_z
    return moved


def moved_grasp(
    *, grasp: GraspCandidate, along_y: float = 0.0, along_z: float = 0.0
) -> GraspCandidate:
    """
    :param grasp: A grasp expressed in the frame of the object it takes.
    :return: `grasp`, moved along the axes of that frame as :func:`moved_pose` moves.
    """
    return GraspCandidate(
        graspable=grasp.graspable,
        grasp_pose=moved_pose(pose=grasp.grasp_pose, along_y=along_y, along_z=along_z),
    )


def grasp_above_the_milk(*, grasp: GraspCandidate) -> GraspCandidate:
    """
    :return: `grasp`, moved up so the gripper closes on the air above the milk.
    """
    return moved_grasp(grasp=grasp, along_z=0.25)


def grasp_beside_the_milk(*, grasp: GraspCandidate) -> GraspCandidate:
    """
    :return: `grasp`, moved along the axis the fingers close along, so only one finger
        touches the milk.
    """
    return moved_grasp(grasp=grasp, along_y=0.06)


def milk_and_its_grasp(*, world) -> tuple[Milk, GraspCandidate]:
    """
    :return: The milk on the counter, and the grasp it is picked up with elsewhere in
        the tests.
    """
    milk = world.get_semantic_annotations_by_type(semantic_annotation_type=Milk)[0]
    return milk, milk.grasp_candidates()[0]


def context_of(*, world) -> StatechartContext:
    """
    :return: A context for `world` that gives no extension.
    """
    return StatechartContext.with_extensions(world=world, extensions=[])


def in_front_of_the_counter(*, robot, world, action: StatechartNode) -> Sequence:
    """
    :return: A plan parking the arms of `robot`, driving it in front of the counter the
        milk stands on, and then running `action`.
    """
    return Sequence(
        nodes=[
            ParkArmsAction(arms=robot.all_arms),
            NavigateAction(
                planar_goal_pose=Pose2Dimensional.from_xy_yaw(
                    x=1.5, y=2.4, reference_frame=world.root
                )
            ),
            action,
        ]
    )


def picking_up_then(
    *, robot, world, grasp: GraspCandidate, then: StatechartNode
) -> Sequence:
    """
    :return: A plan picking up the object of `grasp` with the right arm of `robot` in
        front of the counter, and then running `then`.
    """
    return in_front_of_the_counter(
        robot=robot,
        world=world,
        action=Sequence(
            nodes=[PickUpAction(grasp_candidate=grasp, arm=robot.right_arm), then]
        ),
    )


# %% facts compared by what they state


def test_two_facts_stating_the_same_are_equal(pr2_apartment_context):
    """
    Each contract builds its facts anew, so two facts about the same end effector and
    body have to count as one statement.
    """
    world, robot, _ = pr2_apartment_context
    milk, _ = milk_and_its_grasp(world=world)
    end_effector = robot.right_arm.end_effector

    first = Holding(end_effector=end_effector, body=milk.root)
    second = Holding(end_effector=end_effector, body=milk.root)

    assert first == second
    assert {first} == {second}


def test_facts_about_another_end_effector_or_body_differ(pr2_apartment_context):
    """
    Changing any argument of a fact makes it another statement.
    """
    world, robot, _ = pr2_apartment_context
    milk, _ = milk_and_its_grasp(world=world)
    right = robot.right_arm.end_effector
    holding = Holding(end_effector=right, body=milk.root)

    assert holding != Holding(end_effector=robot.left_arm.end_effector, body=milk.root)
    assert holding != Holding(end_effector=right, body=world.root)


def test_every_fact_compares_by_what_it_states():
    """
    A fact class that does not declare its own equality and hash would compare by
    identity, so two contracts naming the same statement would not meet.
    """
    comparing_by_identity = [
        fact_type.__name__
        for fact_type in recursive_subclasses(Fact)
        if not inspect.isabstract(fact_type)
        and not {"__eq__", "__hash__"} <= vars(fact_type).keys()
    ]

    assert comparing_by_identity == []


# %% contact on every finger


def test_a_grasp_that_closes_on_the_milk_holds_it(pr2_apartment_context):
    """
    Closing the gripper around the milk leaves every finger touching it.
    """
    world, robot, extensions = pr2_apartment_context
    milk, grasp = milk_and_its_grasp(world=world)
    arm = robot.right_arm
    run_plan(
        in_front_of_the_counter(
            robot=robot,
            world=world,
            action=GraspingAction(grasp_candidate=grasp, arm=arm),
        ),
        extensions,
    )

    holding = Holding(end_effector=arm.end_effector, body=milk.root)

    assert ContactOnEveryFinger().is_holding(fact=holding, world=world)


@pytest.mark.parametrize(
    "missing_grasp",
    [grasp_above_the_milk, grasp_beside_the_milk],
    ids=["above", "beside"],
)
def test_a_grasp_that_closes_beside_the_milk_does_not_hold_it(
    pr2_apartment_context, missing_grasp
):
    """
    Both grasps succeed without a contract, since nothing checks that the fingers closed
    on the milk.
    """
    world, robot, extensions = pr2_apartment_context
    milk, grasp = milk_and_its_grasp(world=world)
    arm = robot.right_arm
    grasping = GraspingAction(grasp_candidate=missing_grasp(grasp=grasp), arm=arm)
    run_plan(
        in_front_of_the_counter(robot=robot, world=world, action=grasping), extensions
    )

    holding = Holding(end_effector=arm.end_effector, body=milk.root)

    assert not ContactOnEveryFinger().is_holding(fact=holding, world=world)


def test_holding_is_only_decided_with_evidence_of_holding(pr2_apartment_context):
    """
    Which evidence of holding counts depends on the executor, so a context that gives
    none refuses to decide.
    """
    world, robot, _ = pr2_apartment_context
    milk, _ = milk_and_its_grasp(world=world)
    holding = Holding(end_effector=robot.right_arm.end_effector, body=milk.root)

    with pytest.raises(MissingContextExtensionError):
        holding.is_true(context=context_of(world=world))


# %% resting on something


def test_the_milk_on_the_counter_is_supported(pr2_apartment_context):
    """
    The milk stands on the counter, which holds it up.
    """
    world, _, _ = pr2_apartment_context
    milk, _ = milk_and_its_grasp(world=world)

    assert Supported(body=milk.root).is_true(context=context_of(world=world))


def test_the_milk_picked_up_is_not_supported(pr2_apartment_context):
    """
    The fingers hold the milk from its sides, which does not hold it up the way the
    counter did.
    """
    world, robot, extensions = pr2_apartment_context
    milk, grasp = milk_and_its_grasp(world=world)
    run_plan(
        in_front_of_the_counter(
            robot=robot,
            world=world,
            action=PickUpAction(grasp_candidate=grasp, arm=robot.right_arm),
        ),
        extensions,
    )

    assert not Supported(body=milk.root).is_true(context=context_of(world=world))


# %% checking contracts while a plan runs


def test_a_grasp_that_misses_does_not_achieve_its_effect(pr2_apartment_context):
    """
    A grasp closing on the air above the milk succeeds, but the milk is not held
    afterwards.
    """
    world, robot, extensions = pr2_apartment_context
    _, grasp = milk_and_its_grasp(world=world)
    grasping = GraspingAction(
        grasp_candidate=grasp_above_the_milk(grasp=grasp), arm=robot.right_arm
    )

    with pytest.raises(EffectNotAchieved):
        run_plan(
            in_front_of_the_counter(robot=robot, world=world, action=grasping),
            [*extensions, ContractChecking()],
        )


def test_a_place_needs_the_object_to_be_held(pr2_apartment_context):
    """
    A place started with an empty gripper fails before it moves.
    """
    world, robot, extensions = pr2_apartment_context
    milk, _ = milk_and_its_grasp(world=world)
    place = PlaceAction(
        arm=robot.right_arm,
        graspable=milk,
        goal_pose=milk.root.global_pose,
    )

    with pytest.raises(PreconditionNotMet):
        run_plan(
            in_front_of_the_counter(robot=robot, world=world, action=place),
            [*extensions, ContractChecking()],
        )


def test_putting_the_milk_back_meets_the_contracts_of_the_pick_up_and_the_place(
    pr2_apartment_context,
):
    """
    The pick up leaves the milk held and the place afterwards leaves it no longer held.
    """
    world, robot, extensions = pr2_apartment_context
    milk, grasp = milk_and_its_grasp(world=world)
    arm = robot.right_arm
    plan = picking_up_then(
        robot=robot,
        world=world,
        grasp=grasp,
        then=PlaceAction(arm=arm, graspable=milk, goal_pose=milk.root.global_pose),
    )

    run_plan(plan, [*extensions, ContractChecking()])

    assert not ContactOnEveryFinger().is_holding(
        fact=Holding(end_effector=arm.end_effector, body=milk.root), world=world
    )


def placing_in_the_air(
    *, robot, milk: Milk, contract_edits: list[ContractEdit]
) -> PlaceAction:
    """
    :param contract_edits: The changes made to the contract of the place.
    :return: A place of `milk` with the right arm of `robot`, 20 cm above where the milk
        stands now.
    """
    return PlaceAction(
        arm=robot.right_arm,
        graspable=milk,
        goal_pose=moved_pose(pose=milk.root.global_pose, along_z=0.2),
        contract_edits=contract_edits,
    )


def test_a_place_in_the_air_does_not_achieve_its_effect(pr2_apartment_context):
    """
    A place above the counter lets go of the milk where nothing holds it up, which the
    place itself does not notice.
    """
    world, robot, extensions = pr2_apartment_context
    milk, grasp = milk_and_its_grasp(world=world)
    plan = picking_up_then(
        robot=robot,
        world=world,
        grasp=grasp,
        then=placing_in_the_air(robot=robot, milk=milk, contract_edits=[]),
    )

    with pytest.raises(EffectNotAchieved) as raised:
        run_plan(plan, [*extensions, ContractChecking()])

    assert raised.value.effect.fact == Supported(body=milk.root)


# %% the history of facts


def test_contracts_naming_the_same_statement_share_one_fact(pr2_apartment_context):
    """
    The first instance a contract names stands for the statement from then on.
    """
    world, robot, _ = pr2_apartment_context
    milk, _ = milk_and_its_grasp(world=world)
    end_effector = robot.right_arm.end_effector
    history = FactHistory()
    first = Holding(end_effector=end_effector, body=milk.root)

    timeline = history.track(fact=first)

    assert history.track(fact=Holding(end_effector=end_effector, body=milk.root)) is (
        timeline
    )
    assert timeline.fact is first


def test_a_fact_seen_with_the_same_truth_again_does_not_change(pr2_apartment_context):
    """
    Only a different truth value than the last one seen is a change.
    """
    world, robot, _ = pr2_apartment_context
    milk, _ = milk_and_its_grasp(world=world)
    timeline = FactTimeline(
        fact=Holding(end_effector=robot.right_arm.end_effector, body=milk.root)
    )
    became_true = TruthChange(is_true=True, tick=1, cause=None)
    became_false = TruthChange(is_true=False, tick=3, cause=None)

    timeline.record(change=became_true)
    timeline.record(change=TruthChange(is_true=True, tick=2, cause=None))
    timeline.record(change=became_false)

    assert timeline.changes == [became_true, became_false]


def test_the_history_names_the_actions_that_took_and_released_the_hold(
    pr2_apartment_context,
):
    """
    The grasp inside the pick up makes the milk held, and the place ends it later.
    """
    world, robot, extensions = pr2_apartment_context
    milk, grasp = milk_and_its_grasp(world=world)
    arm = robot.right_arm
    checking = ContractChecking()
    plan = picking_up_then(
        robot=robot,
        world=world,
        grasp=grasp,
        then=PlaceAction(arm=arm, graspable=milk, goal_pose=milk.root.global_pose),
    )

    run_plan(plan, [*extensions, checking])

    [grasping] = [node for node in plan.descendants if isinstance(node, GraspingAction)]
    [place] = [node for node in plan.descendants if isinstance(node, PlaceAction)]
    changes = checking.history.track(
        fact=Holding(end_effector=arm.end_effector, body=milk.root)
    ).changes
    assert [(change.is_true, change.cause) for change in changes] == [
        (True, grasping),
        (False, place),
    ]
    assert changes[0].tick < changes[1].tick


def test_a_trial_keeps_a_history_of_its_own(pr2_apartment_context):
    """
    The place is grounded after the pick up, whose change the history of the plan
    already names, while a trial runs in a copy of the world.
    """
    world, robot, extensions = pr2_apartment_context
    milk, grasp = milk_and_its_grasp(world=world)
    checking = ContractChecking()
    place = a(PlaceAction)(
        arm=robot.right_arm,
        graspable=milk,
        goal_pose=variable_from([milk.root.global_pose]),
    )
    plan = picking_up_then(robot=robot, world=world, grasp=grasp, then=place)

    run_plan(plan, [*extensions, checking])

    changes = checking.history.track(
        fact=Holding(end_effector=robot.right_arm.end_effector, body=milk.root)
    ).changes
    assert [type(change.cause) for change in changes] == [GraspingAction, PlaceAction]


# %% reading a fact on every tick


def test_a_hand_away_from_the_milk_is_seen_not_to_hold_it(pr2_apartment_context):
    """
    In front of the counter the parked gripper is too far from the milk to touch it.
    """
    world, robot, extensions = pr2_apartment_context
    milk, _ = milk_and_its_grasp(world=world)
    run_plan(
        in_front_of_the_counter(
            robot=robot, world=world, action=ParkArmsAction(arms=robot.all_arms)
        ),
        extensions,
    )
    holding = Holding(end_effector=robot.right_arm.end_effector, body=milk.root)

    [seen] = holding.build_observation(
        context=StatechartContext.with_extensions(
            world=world, extensions=[*extensions, ContactOnEveryFinger()]
        )
    ).evaluate()

    assert seen == ObservationStateValue.FALSE


def test_geometry_alone_cannot_tell_that_a_closed_hand_holds_the_milk(
    pr2_apartment_context,
):
    """
    A hand closed on the milk and one closed beside it look alike to geometry.
    """
    world, robot, extensions = pr2_apartment_context
    milk, grasp = milk_and_its_grasp(world=world)
    arm = robot.right_arm
    run_plan(
        in_front_of_the_counter(
            robot=robot,
            world=world,
            action=GraspingAction(grasp_candidate=grasp, arm=arm),
        ),
        extensions,
    )
    holding = Holding(end_effector=arm.end_effector, body=milk.root)

    [seen] = holding.build_observation(
        context=StatechartContext.with_extensions(
            world=world, extensions=[*extensions, ContactOnEveryFinger()]
        )
    ).evaluate()

    assert seen == ObservationStateValue.UNKNOWN


def leaving_the_milk_behind_and_placing_it(*, robot, world) -> Sequence:
    """
    :return: A plan picking up the milk, leaving it where the pick up lifted it, and
        then placing it further along the counter, so the gripper arrives empty.
    """
    milk, grasp = milk_and_its_grasp(world=world)
    return picking_up_then(
        robot=robot,
        world=world,
        grasp=grasp,
        then=Sequence(
            nodes=[
                MoveBranch(branch_root=milk.root, new_parent=world.root),
                PlaceAction(
                    arm=robot.right_arm,
                    graspable=milk,
                    goal_pose=moved_pose(pose=milk.root.global_pose, along_y=0.4),
                ),
            ]
        ),
    )


def test_a_place_fails_once_the_object_is_no_longer_in_the_gripper(
    pr2_apartment_context,
):
    """
    The place starts with the fingers still around the milk, and fails on its way to the
    target, before it sets anything down.
    """
    world, robot, extensions = pr2_apartment_context

    with pytest.raises(FactBecameFalse):
        run_plan(
            leaving_the_milk_behind_and_placing_it(robot=robot, world=world), extensions
        )


def test_the_history_records_a_lost_hold_without_a_cause(pr2_apartment_context):
    """
    No action ended the hold, so its end is a change nothing explains.
    """
    world, robot, extensions = pr2_apartment_context
    milk, _ = milk_and_its_grasp(world=world)
    checking = ContractChecking()
    plan = leaving_the_milk_behind_and_placing_it(robot=robot, world=world)

    with pytest.raises(FactBecameFalse):
        run_plan(plan, [*extensions, checking])

    [grasping] = [node for node in plan.descendants if isinstance(node, GraspingAction)]
    changes = checking.history.track(
        fact=Holding(end_effector=robot.right_arm.end_effector, body=milk.root)
    ).changes
    assert [(change.is_true, change.cause) for change in changes] == [
        (True, grasping),
        (False, None),
    ]


# %% facts an action keeps true


def mixing_with(*, robot, tool: Body, container: Body) -> MixingAction:
    """
    :return: A mixing in `container` with `tool` as the whisk.
    """
    return MixingAction(container=container, arm=robot.right_arm, tool=Whisk(root=tool))


def wiping_with(*, robot, tool: Body, container: Body) -> WipingAction:
    """
    :return: A wipe of `container` with `tool` as the sponge.
    """
    return WipingAction(arm=robot.right_arm, tool=Sponge(root=tool), surface=container)


def pouring_with(*, robot, tool: Body, container: Body) -> PouringAction:
    """
    :return: A pouring from `tool` as the cup into `container`.
    """
    return PouringAction(
        target_container=container,
        source_container=PouringCup(root=tool),
        arm=robot.right_arm,
    )


tool_actions = pytest.mark.parametrize(
    "tool_action", [mixing_with, wiping_with, pouring_with], ids=lambda f: f.__name__
)


def a_tool_out_of_reach_and_a_container(*, world, robot) -> tuple[Body, Body]:
    """
    :return: A tool the kinematic structure hangs on the right hand of `robot`, as a
        missed grasp leaves it, but half a metre away from it, and a container to use
        it on.
    """
    return (
        _attach_box_to_gripper(
            world, robot, "tool_out_of_reach", (0.04, 0.04, 0.2), 0.5
        ),
        _add_box_body(world, "container", (0.2, 0.2, 0.1), (2.4, 2.2, 1.0)),
    )


@tool_actions
def test_an_action_runs_its_steps_beside_the_facts_it_keeps_true(
    pr2_apartment_context, tool_action
):
    """
    Each fact kept true is watched for as long as the action runs, whichever way the
    action runs its steps.
    """
    world, robot, extensions = pr2_apartment_context
    tool, container = a_tool_out_of_reach_and_a_container(world=world, robot=robot)
    action = tool_action(robot=robot, tool=tool, container=container)

    expand(action, extensions)

    [monitor] = [node for node in action.descendants if isinstance(node, FactStaysTrue)]
    assert monitor.fact == action.tool_hold
    assert isinstance(monitor.parent_node, Parallel)
    assert monitor.parent_node in [action, *action.nodes]


@tool_actions
def test_a_tool_action_fails_once_its_tool_is_seen_out_of_the_hand(
    pr2_apartment_context, tool_action
):
    """
    A tool out of reach of the hand cannot be in it, so the action fails before its
    motion gets anywhere.
    """
    world, robot, extensions = pr2_apartment_context
    tool, container = a_tool_out_of_reach_and_a_container(world=world, robot=robot)

    with pytest.raises(FactBecameFalse):
        run_plan(tool_action(robot=robot, tool=tool, container=container), extensions)


def test_a_tool_action_needs_its_tool_held_when_it_starts(pr2_apartment_context):
    """
    A fact kept true has to be true already when the action starts.
    """
    world, robot, extensions = pr2_apartment_context
    tool, container = a_tool_out_of_reach_and_a_container(world=world, robot=robot)
    mixing = mixing_with(robot=robot, tool=tool, container=container)

    with pytest.raises(PreconditionNotMet) as raised:
        run_plan(mixing, [*extensions, ContractChecking()])

    assert raised.value.fact == mixing.tool_hold


# %% editing the contract of one action


def leaving_unsupported(*, milk: Milk) -> RemoveEffect:
    """
    :return: The edit dropping the effect of a place that the milk ends up supported.
    """
    return RemoveEffect(effect=BecomesTrue(fact=Supported(body=milk.root)))


def test_a_place_without_its_support_effect_succeeds_in_the_air(
    pr2_apartment_context,
):
    """
    A place that lets go of the milk above where it lands is not held to leaving it
    supported.
    """
    world, robot, extensions = pr2_apartment_context
    milk, grasp = milk_and_its_grasp(world=world)
    plan = picking_up_then(
        robot=robot,
        world=world,
        grasp=grasp,
        then=placing_in_the_air(
            robot=robot, milk=milk, contract_edits=[leaving_unsupported(milk=milk)]
        ),
    )

    run_plan(plan, [*extensions, ContractChecking()])

    assert not Supported(body=milk.root).is_true(context=context_of(world=world))


def test_removing_an_effect_the_contract_does_not_state_raises(pr2_apartment_context):
    """
    An effect to remove has to be named exactly as the action states it, so a typo
    cannot leave the contract unchanged unnoticed.
    """
    world, robot, _ = pr2_apartment_context
    milk, _ = milk_and_its_grasp(world=world)
    not_stated = RemoveEffect(effect=BecomesFalse(fact=Supported(body=milk.root)))
    place = placing_in_the_air(robot=robot, milk=milk, contract_edits=[not_stated])

    with pytest.raises(EffectNotInContract) as raised:
        _ = place.contract

    assert raised.value.effect == not_stated.effect


def test_an_added_effect_is_checked(pr2_apartment_context):
    """
    A pick up told to leave the milk supported fails, since it lifts the milk off the
    counter.
    """
    world, robot, extensions = pr2_apartment_context
    milk, grasp = milk_and_its_grasp(world=world)
    staying_supported = AddEffect(effect=BecomesTrue(fact=Supported(body=milk.root)))
    pick_up = PickUpAction(
        grasp_candidate=grasp, arm=robot.right_arm, contract_edits=[staying_supported]
    )

    with pytest.raises(EffectNotAchieved) as raised:
        run_plan(
            in_front_of_the_counter(robot=robot, world=world, action=pick_up),
            [*extensions, ContractChecking()],
        )

    assert raised.value.effect == staying_supported.effect


def test_a_fact_added_as_maintained_fails_the_action_once_seen_false(
    pr2_apartment_context,
):
    """
    A pick up with the right hand told to keep the milk in the left one fails, since the
    milk is out of the left hand's reach.
    """
    world, robot, extensions = pr2_apartment_context
    milk, grasp = milk_and_its_grasp(world=world)
    held_by_the_left_hand = Holding(
        end_effector=robot.left_arm.end_effector, body=milk.root
    )
    pick_up = PickUpAction(
        grasp_candidate=grasp,
        arm=robot.right_arm,
        contract_edits=[MaintainFact(fact=held_by_the_left_hand)],
    )

    with pytest.raises(FactBecameFalse) as raised:
        run_plan(
            in_front_of_the_counter(robot=robot, world=world, action=pick_up),
            extensions,
        )

    assert raised.value.fact == held_by_the_left_hand


def test_an_action_tried_in_a_copy_of_the_world_keeps_its_contract_edits(
    pr2_apartment_context,
):
    """
    A trial builds the action anew from its parameters onto a copy of the world, so the
    edits arrive referring to the copy.
    """
    world, robot, _ = pr2_apartment_context
    milk, _ = milk_and_its_grasp(world=world)
    place = placing_in_the_air(
        robot=robot, milk=milk, contract_edits=[leaving_unsupported(milk=milk)]
    )
    copied_world = deepcopy(world)

    [edit] = place.rebound_to(world=copied_world).contract_edits

    assert edit.effect.fact.body is copied_world.get_kinematic_structure_entity_by_id(
        entity_id=milk.root.id
    )


def test_an_action_is_sent_with_its_contract_edits(pr2_apartment_context):
    """
    A receiver checks the contract of the action it runs, so the edits have to arrive
    with it.
    """
    world, robot, extensions = pr2_apartment_context
    milk, _ = milk_and_its_grasp(world=world)
    place = placing_in_the_air(
        robot=robot, milk=milk, contract_edits=[leaving_unsupported(milk=milk)]
    )
    executor = simulated_executor(extensions)

    received = StatechartSentThroughJSON.received_in(
        sent=statechart_of(executor, place), context=executor.context
    ).received

    assert received.get_node_by_index(index=place.index).contract_edits == [
        leaving_unsupported(milk=milk)
    ]


def test_a_place_statement_hands_its_contract_edits_to_every_candidate(
    pr2_apartment_context,
):
    """
    Every trial of the statement checks the contract of its candidate, so a candidate
    that lost the edit would fail its trial for leaving the milk in the air.
    """
    world, robot, extensions = pr2_apartment_context
    milk, grasp = milk_and_its_grasp(world=world)
    place = a(PlaceAction)(
        arm=robot.right_arm,
        graspable=milk,
        goal_pose=variable_from([moved_pose(pose=milk.root.global_pose, along_z=0.2)]),
        contract_edits=[leaving_unsupported(milk=milk)],
    )
    plan = picking_up_then(robot=robot, world=world, grasp=grasp, then=place)

    run_plan(plan, [*extensions, ContractChecking()])

    [placed] = [node for node in plan.descendants if isinstance(node, PlaceAction)]
    assert placed.contract_edits == [leaving_unsupported(milk=milk)]


def test_an_edit_stated_as_a_statement_names_the_object_its_candidate_has(
    pr2_apartment_context,
):
    """
    An edit about the object of an open statement is itself stated as a statement, so
    the candidate gets the edit about its own object.
    """
    world, robot, extensions = pr2_apartment_context
    milk, grasp = milk_and_its_grasp(world=world)
    open_milk = variable_from([milk])
    staying_supported = an(AddEffect)(
        effect=a(BecomesTrue)(fact=a(Supported)(body=open_milk.root))
    )
    place = a(PlaceAction)(
        arm=robot.right_arm,
        graspable=open_milk,
        goal_pose=variable_from([milk.root.global_pose]),
        contract_edits=[staying_supported],
    )
    plan = picking_up_then(robot=robot, world=world, grasp=grasp, then=place)

    run_plan(plan, [*extensions, ContractChecking()])

    [placed] = [node for node in plan.descendants if isinstance(node, PlaceAction)]
    assert placed.contract_edits == [
        AddEffect(effect=BecomesTrue(fact=Supported(body=milk.root)))
    ]


def test_a_removed_effect_stated_as_a_statement_names_the_object_its_candidate_has(
    pr2_apartment_context,
):
    """
    An effect to remove about the object of an open statement is itself stated as a
    statement, so the candidate drops the effect about its own object.
    """
    world, robot, extensions = pr2_apartment_context
    milk, grasp = milk_and_its_grasp(world=world)
    open_milk = variable_from([milk])
    place = a(PlaceAction)(
        arm=robot.right_arm,
        graspable=open_milk,
        goal_pose=variable_from([moved_pose(pose=milk.root.global_pose, along_z=0.2)]),
        contract_edits=[
            an(RemoveEffect)(
                effect=a(BecomesTrue)(fact=a(Supported)(body=open_milk.root))
            )
        ],
    )
    plan = picking_up_then(robot=robot, world=world, grasp=grasp, then=place)

    run_plan(plan, [*extensions, ContractChecking()])

    [placed] = [node for node in plan.descendants if isinstance(node, PlaceAction)]
    assert placed.contract_edits == [leaving_unsupported(milk=milk)]


def test_a_fact_about_an_open_object_raises(pr2_apartment_context):
    """
    A fact states something about one object, so naming the object of an open
    statement refuses to build it instead of failing once a trial copies it.
    """
    world, robot, _ = pr2_apartment_context
    milk, _ = milk_and_its_grasp(world=world)
    open_milk = variable_from([milk])

    with pytest.raises(FactAboutOpenObject) as raised:
        Holding(end_effector=robot.right_arm.end_effector, body=open_milk.root)

    assert raised.value.fact_type is Holding
    assert raised.value.field_name == "body"


def test_no_model_describes_the_contract_edits_of_a_statement(pr2_apartment_context):
    """
    A model chooses the parameters of an action, while the edits of its contract are
    stated for each statement.
    """
    world, robot, _ = pr2_apartment_context
    milk, _ = milk_and_its_grasp(world=world)
    held_by_the_left_hand = Holding(
        end_effector=robot.left_arm.end_effector, body=milk.root
    )

    def placing(*, contract_edits: list[ContractEdit]) -> UnderspecifiedParameters:
        return UnderspecifiedParameters(
            statement=a(PlaceAction)(
                arm=robot.right_arm,
                graspable=milk,
                goal_pose=variable_from([milk.root.global_pose]),
                contract_edits=contract_edits,
            )
        )

    assert (
        placing(contract_edits=[MaintainFact(fact=held_by_the_left_hand)]).variables
        == placing(contract_edits=[]).variables
    )


# %% an enforced fact that is seen false again


@dataclass(kw_only=True, unsafe_hash=True)
class FactTrueAtScriptedTicks(EnforceableFact):
    """
    A fact that is true on the ticks a script says, whatever the world is like.
    """

    truths: tuple[bool, ...]
    """
    Whether the fact is true on each tick, the last one for every tick after.
    """

    def truth_at(self, *, tick: int) -> ObservationStateValue:
        """
        :return: What a node observes on `tick`.
        """
        if self.truths[min(tick, len(self.truths) - 1)]:
            return ObservationStateValue.TRUE
        return ObservationStateValue.FALSE

    def is_true(self, *, context: StatechartContext) -> bool:
        return self.truth_at(tick=context.tick_count) == ObservationStateValue.TRUE

    def create_watcher(self, *, context: StatechartContext) -> StatechartNode:
        return WatchingScriptedTruth(fact=self)

    def build_enforcement(self, *, context: StatechartContext) -> StatechartNode:
        return MovingTowardsScriptedTruth(fact=self)


@dataclass(eq=False, repr=False, kw_only=True)
class MovingTowardsScriptedTruth(EndedByOwner, StatechartNode):
    """
    A motion that observes what :attr:`fact` scripts for each tick.
    """

    fact: FactTrueAtScriptedTicks
    """
    The fact scripting what this node observes.
    """

    def on_tick(self) -> ObservationStateValue:
        return self.fact.truth_at(tick=self.context.tick_count)


@dataclass(eq=False, repr=False, kw_only=True)
class WatchingScriptedTruth(FactWatcher):
    """
    A watcher that observes what :attr:`fact` scripts for each tick.
    """

    fact: FactTrueAtScriptedTicks
    """
    The fact scripting what this node observes.
    """

    def on_tick(self) -> ObservationStateValue:
        return self.fact.truth_at(tick=self.context.tick_count)


def enforcing_for_ten_ticks(
    *, fact: FactTrueAtScriptedTicks, extensions
) -> tuple[EnforcedFactStaysTrue, StatechartNode]:
    """
    Run an :class:`EnforcedFactStaysTrue` of `fact` beside a counter ending the
    statechart after ten ticks.

    :return: The node enforcing `fact`, run, and the watcher beneath it.
    """
    context = context_of_extensions(extensions)
    enforcing = EnforcedFactStaysTrue(
        name="enforcing",
        nodes=[
            fact.build_enforcement(context=context),
            fact.create_watcher(context=context),
        ],
    )
    counter = CountTicks(ticks=10)
    statechart = Statechart(context=context)
    statechart.add_nodes(
        nodes=[enforcing, counter, EndStatechart.when_true(node=counter)]
    )
    executor = StatechartExecutor(context=statechart.context)
    executor.compile(statechart=statechart)
    executor.tick_until_end(timeout=100)
    return enforcing, enforcing.nodes[1]


def test_a_fact_seen_false_after_it_was_reached_fails_the_enforcing(
    pr2_apartment_context,
):
    """
    The motion reaches the fact, which is then lost again.
    """
    _, _, extensions = pr2_apartment_context
    fact = FactTrueAtScriptedTicks(truths=(False,) * 3 + (True,) * 3 + (False,))

    with pytest.raises(FactBecameFalse) as raised:
        enforcing_for_ten_ticks(fact=fact, extensions=extensions)

    assert raised.value.fact == fact


def test_a_fact_that_stays_true_once_reached_does_not_fail_the_enforcing(
    pr2_apartment_context,
):
    _, _, extensions = pr2_apartment_context
    fact = FactTrueAtScriptedTicks(truths=(False,) * 3 + (True,))

    _, watcher = enforcing_for_ten_ticks(fact=fact, extensions=extensions)

    assert watcher.life_cycle_state == LifeCycleValue.RUNNING


def test_a_fact_not_yet_true_does_not_fail_the_enforcing(pr2_apartment_context):
    """
    The watcher waits for the motion to arrive, so the fact may be false until then.
    """
    _, _, extensions = pr2_apartment_context
    fact = FactTrueAtScriptedTicks(truths=(False,))

    _, watcher = enforcing_for_ten_ticks(fact=fact, extensions=extensions)

    assert watcher.life_cycle_state == LifeCycleValue.NOT_STARTED


# %% the contract of actions that follow one another


@dataclass(kw_only=True, unsafe_hash=True)
class ThingAt(RobotStateFact):
    """
    A fact about the robot's state, which any later action may change.
    """

    place: str

    def is_true(self, *, context: StatechartContext) -> bool:
        return True


@dataclass(kw_only=True, unsafe_hash=True)
class ThingLit(Fact):
    """
    A fact about the world, which only an effect on the same fact changes.
    """

    thing: str

    def is_true(self, *, context: StatechartContext) -> bool:
        return True


def test_a_precondition_an_earlier_action_establishes_is_not_needed_by_the_sequence():
    contract = Contract.from_sequence(
        contracts=[
            Contract(effects=[BecomesTrue(fact=ThingLit(thing="lamp"))]),
            Contract(robot_preconditions=[ThingLit(thing="lamp")]),
        ]
    )

    assert contract.robot_preconditions == []


def test_a_precondition_no_earlier_action_establishes_is_needed_by_the_sequence():
    contract = Contract.from_sequence(
        contracts=[
            Contract(robot_preconditions=[ThingLit(thing="lamp")]),
            Contract(effects=[BecomesTrue(fact=ThingLit(thing="lamp"))]),
        ]
    )

    assert contract.robot_preconditions == [ThingLit(thing="lamp")]


def test_a_precondition_two_actions_share_is_needed_once():
    contract = Contract.from_sequence(
        contracts=[
            Contract(world_preconditions=[ThingLit(thing="lamp")]),
            Contract(world_preconditions=[ThingLit(thing="lamp")]),
        ]
    )

    assert contract.world_preconditions == [ThingLit(thing="lamp")]


def test_an_effect_a_later_action_reverses_is_left_as_the_later_action_has_it():
    contract = Contract.from_sequence(
        contracts=[
            Contract(effects=[BecomesTrue(fact=ThingLit(thing="lamp"))]),
            Contract(effects=[BecomesFalse(fact=ThingLit(thing="lamp"))]),
        ]
    )

    assert contract.effects == [BecomesFalse(fact=ThingLit(thing="lamp"))]


def test_a_fact_about_the_robot_is_dropped_once_a_later_action_has_an_effect():
    contract = Contract.from_sequence(
        contracts=[
            Contract(effects=[BecomesTrue(fact=ThingAt(place="kitchen"))]),
            Contract(effects=[BecomesTrue(fact=ThingLit(thing="lamp"))]),
        ]
    )

    assert contract.effects == [BecomesTrue(fact=ThingLit(thing="lamp"))]


def test_a_fact_about_the_robot_stays_where_a_later_action_has_no_effect():
    contract = Contract.from_sequence(
        contracts=[
            Contract(effects=[BecomesTrue(fact=ThingAt(place="kitchen"))]),
            Contract(robot_preconditions=[ThingLit(thing="lamp")]),
        ]
    )

    assert contract.effects == [BecomesTrue(fact=ThingAt(place="kitchen"))]


def test_the_effects_of_one_action_do_not_undo_each_other():
    contract = Contract.from_sequence(
        contracts=[
            Contract(
                effects=[
                    BecomesTrue(fact=ThingAt(place="kitchen")),
                    BecomesTrue(fact=ThingLit(thing="lamp")),
                ]
            ),
        ]
    )

    assert contract.effects == [
        BecomesTrue(fact=ThingAt(place="kitchen")),
        BecomesTrue(fact=ThingLit(thing="lamp")),
    ]


def test_a_fact_about_the_world_stays_through_a_later_effect_on_another_fact():
    contract = Contract.from_sequence(
        contracts=[
            Contract(effects=[BecomesTrue(fact=ThingLit(thing="lamp"))]),
            Contract(effects=[BecomesTrue(fact=ThingLit(thing="fan"))]),
        ]
    )

    assert contract.effects == [
        BecomesTrue(fact=ThingLit(thing="lamp")),
        BecomesTrue(fact=ThingLit(thing="fan")),
    ]


def test_a_fact_kept_true_by_one_action_is_not_kept_by_the_sequence():
    contract = Contract.from_sequence(
        contracts=[
            Contract(maintained_facts=[FactTrueAtScriptedTicks(truths=(True,))]),
        ]
    )

    assert contract.maintained_facts == []


def test_a_robot_that_turned_to_face_something_no_longer_stands_as_it_arrived(
    pr2_apartment_context,
):
    world, _, _ = pr2_apartment_context
    arrival = RobotAt(
        base_pose=Pose2Dimensional.from_xy_yaw(x=1, y=2, reference_frame=world.root),
        position_threshold=0.01,
        orientation_threshold=0.01,
    )
    facing = RobotFacing(
        look_target=Pose3Dimensional(reference_frame=world.root), threshold=0.01
    )

    contract = Contract.from_sequence(
        contracts=[
            Contract(effects=[BecomesTrue(fact=arrival)]),
            Contract(effects=[BecomesTrue(fact=facing)]),
        ]
    )

    assert contract.effects == [BecomesTrue(fact=facing)]


def test_letting_go_of_the_milk_ends_that_it_is_held_upright(pr2_apartment_context):
    world, robot, _ = pr2_apartment_context
    milk, _ = milk_and_its_grasp(world=world)
    end_effector = robot.right_arm.end_effector
    holding = Holding(end_effector=end_effector, body=milk.root)

    contract = Contract.from_sequence(
        contracts=[
            Contract(enforced_facts=[HeldUpright(end_effector=end_effector)]),
            Contract(effects=[BecomesFalse(fact=holding)]),
        ]
    )

    assert contract.effects == [BecomesFalse(fact=holding)]


def test_facing_two_equal_targets_is_the_same_statement(pr2_apartment_context):
    world, _, _ = pr2_apartment_context

    def facing_the_target() -> RobotFacing:
        return RobotFacing(
            look_target=Pose3Dimensional.from_xyz_rpy(
                x=2, y=1, z=1, reference_frame=world.root
            ),
            threshold=0.01,
        )

    assert facing_the_target() == facing_the_target()
    assert len({facing_the_target(), facing_the_target()}) == 1


def test_facing_and_looking_at_a_target_declares_that_the_robot_faces_it(
    pr2_apartment_context,
):
    world, _, _ = pr2_apartment_context
    target = Pose3Dimensional.from_xyz_rpy(x=2, y=1, z=1, reference_frame=world.root)
    action = FaceAndLookAtAction(
        face_at=FaceAtAction(look_target=target),
        look_at=LookAtAction(look_target=target),
    )

    assert action.contract == Contract(
        effects=[
            BecomesTrue(
                fact=RobotFacing(look_target=target, threshold=Pointing.threshold)
            )
        ]
    )


def pick_and_place_of_the_milk_back(*, robot, milk: Milk, grasp: GraspCandidate):
    """
    :return: A pick-and-place of the milk with the right arm that puts it back where it
        stood.
    """
    return PickAndPlaceAction(
        pick_up=PickUpAction(grasp_candidate=grasp, arm=robot.right_arm),
        place=PlaceAction(
            arm=robot.right_arm, graspable=milk, goal_pose=milk.root.global_pose
        ),
    )


def test_picking_up_and_placing_declares_that_the_milk_is_put_down(
    pr2_apartment_context,
):
    """
    The hold the pick-up takes is released by the place, which needs nothing before it.
    """
    world, robot, _ = pr2_apartment_context
    milk, grasp = milk_and_its_grasp(world=world)
    action = pick_and_place_of_the_milk_back(robot=robot, milk=milk, grasp=grasp)

    assert action.contract == Contract(
        effects=[
            BecomesFalse(
                fact=Holding(end_effector=robot.right_arm.end_effector, body=milk.root)
            ),
            BecomesTrue(fact=Supported(body=milk.root)),
        ]
    )


def test_a_place_edit_reaches_the_contract_of_the_pick_and_place_around_it(
    pr2_apartment_context,
):
    world, robot, _ = pr2_apartment_context
    milk, grasp = milk_and_its_grasp(world=world)
    action = pick_and_place_of_the_milk_back(robot=robot, milk=milk, grasp=grasp)
    action.place.contract_edits = [
        RemoveEffect(effect=BecomesTrue(fact=Supported(body=milk.root)))
    ]

    assert BecomesTrue(fact=Supported(body=milk.root)) not in action.contract.effects


def test_a_pick_and_place_meets_its_own_contract(pr2_apartment_context):
    world, robot, extensions = pr2_apartment_context
    milk, grasp = milk_and_its_grasp(world=world)
    action = pick_and_place_of_the_milk_back(robot=robot, milk=milk, grasp=grasp)

    run_plan(
        in_front_of_the_counter(robot=robot, world=world, action=action),
        [*extensions, ContractChecking()],
    )

    assert all(
        effect.fact.is_true(context=context_of(world=world))
        == effect.is_true_afterwards
        for effect in action.contract.effects
        if isinstance(effect.fact, Supported)
    )


def test_a_pick_and_place_fails_where_its_own_contract_is_not_met(
    pr2_apartment_context,
):
    """
    The milk is no longer held once it is put down, so an effect that it is held fails
    the pick-and-place itself, not one of its steps.
    """
    world, robot, extensions = pr2_apartment_context
    milk, grasp = milk_and_its_grasp(world=world)
    action = pick_and_place_of_the_milk_back(robot=robot, milk=milk, grasp=grasp)
    action.contract_edits = [
        AddEffect(
            effect=BecomesTrue(
                fact=Holding(end_effector=robot.right_arm.end_effector, body=milk.root)
            )
        )
    ]

    with pytest.raises(EffectNotAchieved) as raised:
        run_plan(
            in_front_of_the_counter(robot=robot, world=world, action=action),
            [*extensions, ContractChecking()],
        )

    assert raised.value.action is action


# %% grounding against the contracts


def test_grounding_passes_over_a_grasp_that_would_miss(pr2_apartment_context):
    """
    The grasp above the milk is the first candidate and would succeed its trial if the
    trial did not check that the gripper ends up holding the milk.
    """
    world, robot, extensions = pr2_apartment_context
    _, grasp = milk_and_its_grasp(world=world)
    above = grasp_above_the_milk(grasp=grasp)
    statement = a(GraspingAction)(
        grasp_candidate=variable_from([above, grasp]), arm=robot.right_arm
    )
    plan = in_front_of_the_counter(robot=robot, world=world, action=statement)

    run_plan(plan, extensions)

    [grasping] = [node for node in plan.descendants if isinstance(node, GraspingAction)]
    assert grasping.grasp_candidate is grasp
