"""
Tests for publishing the state of a running plan, see
:class:`~coraplex.plans.plan_state_publishing.PlanStatePublishing`.
"""

from __future__ import annotations

import threading

import pytest
from diagnostic_msgs.msg import DiagnosticArray
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from coraplex.exceptions import PlanStatePublishingWithoutRosNode
from coraplex.plans.executors import PlanProgress
from coraplex.plans.plan_state_publishing import PlanStateKey, PlanStatePublishing
from coraplex.robot_plans.actions.core.robot_body import MoveTorsoAction
from cramph.context import ContextExtension
from cramph.data_types import ObservationStateValue
from cramph.nodes_for_testing import NodeFailingOnObservingFalse
from semantic_digital_twin.datastructures.definitions import TorsoState
from semantic_digital_twin.robots.pr2 import PR2
from ...plan_running import robot_extensions, simulated_executor, statechart_of

# %% the robot performing the plans


@pytest.fixture
def pr2_plan_extensions(pr2_world_copy) -> list[ContextExtension]:
    """
    The context extensions of plans the PR2 performs alone in its world.
    """
    return robot_extensions(pr2_world_copy.get_semantic_annotations_by_type(PR2)[0])


# %% the plan as a whole


def test_a_compiled_plan_that_has_not_ended_is_published_as_running(
    pr2_plan_extensions, rclpy_node
) -> None:
    publishing = PlanStatePublishing()
    executor = simulated_executor(
        pr2_plan_extensions, ros_node=rclpy_node, extensions=[publishing]
    )

    executor.compile(
        statechart=statechart_of(executor, MoveTorsoAction(torso_state=TorsoState.HIGH))
    )

    [plan_status, *_] = publishing.plan_state().status
    assert plan_status.name == PlanStateKey.PLAN
    assert plan_status.message == PlanProgress.RUNNING


def test_a_plan_that_succeeded_is_published_as_succeeded(
    pr2_plan_extensions, rclpy_node
) -> None:
    publishing = PlanStatePublishing()
    executor = simulated_executor(
        pr2_plan_extensions, ros_node=rclpy_node, extensions=[publishing]
    )

    executor.compile(
        statechart=statechart_of(executor, MoveTorsoAction(torso_state=TorsoState.HIGH))
    )
    executor.execute()

    [plan_status, *_] = publishing.plan_state().status
    assert plan_status.message == PlanProgress.SUCCEEDED


def test_a_plan_that_failed_is_published_as_failed(
    pr2_plan_extensions, rclpy_node
) -> None:
    publishing = PlanStatePublishing()
    executor = simulated_executor(
        pr2_plan_extensions, ros_node=rclpy_node, extensions=[publishing]
    )

    executor.compile(
        statechart=statechart_of(
            executor,
            NodeFailingOnObservingFalse(observation=ObservationStateValue.FALSE),
        )
    )
    executor.attempt()

    [plan_status, *_] = publishing.plan_state().status
    assert plan_status.message == PlanProgress.FAILED


# %% the nodes of the plan


def test_every_node_is_published_with_its_life_cycle_state(
    pr2_plan_extensions, rclpy_node
) -> None:
    publishing = PlanStatePublishing()
    executor = simulated_executor(
        pr2_plan_extensions, ros_node=rclpy_node, extensions=[publishing]
    )

    executor.compile(
        statechart=statechart_of(executor, MoveTorsoAction(torso_state=TorsoState.HIGH))
    )
    executor.execute()

    [_, *node_statuses] = publishing.plan_state().status
    assert {status.name: status.message for status in node_statuses} == {
        node.unique_name: node.life_cycle_state.name
        for node in executor.statechart.nodes
    }


# %% publishing on the topic


def test_the_state_a_plan_ended_in_reaches_a_subscriber(
    pr2_plan_extensions, rclpy_node
) -> None:
    publishing = PlanStatePublishing()
    executor = simulated_executor(
        pr2_plan_extensions, ros_node=rclpy_node, extensions=[publishing]
    )
    succeeded = threading.Event()

    def notice_success(message: DiagnosticArray) -> None:
        if message.status[0].message == PlanProgress.SUCCEEDED:
            succeeded.set()

    rclpy_node.create_subscription(
        DiagnosticArray,
        publishing.topic_name,
        notice_success,
        QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        ),
    )

    executor.compile(
        statechart=statechart_of(executor, MoveTorsoAction(torso_state=TorsoState.HIGH))
    )
    executor.execute()

    assert succeeded.wait(timeout=5.0)


def test_publishing_without_a_ros_node_is_refused(pr2_plan_extensions) -> None:
    executor = simulated_executor(
        pr2_plan_extensions, extensions=[PlanStatePublishing()]
    )

    with pytest.raises(PlanStatePublishingWithoutRosNode):
        executor.compile(
            statechart=statechart_of(
                executor, MoveTorsoAction(torso_state=TorsoState.HIGH)
            )
        )
