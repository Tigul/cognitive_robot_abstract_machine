"""
Tests of applying the states Giskard reports to the statechart of a client.
"""

import json
from dataclasses import dataclass, field

import numpy as np
import pytest

from cramph.context import StatechartContext
from cramph.data_types import LifeCycleValue
from cramph.monitors import CountSimulationTimeSeconds
from cramph.node import StatechartNode
from cramph.reported_statechart import NodeStatesReceiver
from cramph.state_history import StateHistory, StateHistoryObserver
from cramph.statechart import Statechart
from giskardpy.middleware.ros2.action_server import GoalOutcome
from giskardpy.middleware.ros2.motion_goal import MotionGoal
from giskardpy.motion_statechart.graph_node import EndMotion
from krrood_synchronization.messages import Sender
from semantic_digital_twin.input_synchronization import InputSynchronizer
from semantic_digital_twin.world import World

from ...cramph_test.test_statechart.test_statechart_stream import deliver
from .test_child_choices import ChoosingGoal, choosing_motion_server
from .test_motion_server import (
    GoalQueueMimic,
    MotionServerFixture,
    feedback_data,
    motion_server,
)

# %% mimics


@dataclass(kw_only=True)
class ObserverRecordingLifeCycles(StateHistoryObserver):
    """
    Records the life cycle state one node has in every snapshot a history tells it
    about.
    """

    node: StatechartNode
    """
    The node whose life cycle state is recorded.
    """

    life_cycle_states: list[LifeCycleValue] = field(default_factory=list)
    """
    The life cycle state of :attr:`node` in every snapshot, in the order they were
    recorded.
    """

    statechart_ended: list[bool] = field(default_factory=list)
    """
    Whether the statechart of :attr:`node` had ended in every snapshot, in the order
    they were recorded.
    """

    def on_state_change(self, *, history: StateHistory) -> None:
        self.life_cycle_states.append(history.latest_item.life_cycle_state[self.node])
        self.statechart_ended.append(self.node.statechart.is_ended())


@dataclass(kw_only=True)
class ClientFollowingTheStates(InputSynchronizer):
    """
    Stands in for a client that follows the states of the running goal in every
    feedback, from inside the control loop.
    """

    statechart: Statechart | None = None
    """
    The client's copy of the statechart sent as the goal.
    """

    action_server: GoalQueueMimic | None = None
    """
    The action server whose feedback is read.
    """

    node_states_receiver: NodeStatesReceiver = field(
        default_factory=NodeStatesReceiver, init=False
    )
    """
    Takes over the node states of the feedback, as the client of Giskard does.
    """

    _read_feedback_count: int = field(default=0, init=False)
    """
    How many feedback messages were followed so far.
    """

    def apply(self) -> bool:
        messages = self.action_server.feedback_messages
        for message in messages[self._read_feedback_count :]:
            self._follow(feedback=feedback_data(message))
        self._read_feedback_count = len(messages)
        return False

    def _follow(self, *, feedback: dict) -> None:
        """
        :param feedback: One feedback of the running goal.
        """
        self.node_states_receiver.take_over_node_states(
            payload=feedback, statechart=self.statechart
        )


# %% following a running goal


def test_the_client_sees_a_node_run_before_the_goal_ends(
    motion_server: MotionServerFixture,
) -> None:
    """
    A client following a goal sees a node running while the statechart has not ended
    yet, and ended at last.
    """
    statechart = Statechart(context=StatechartContext(world=World()))
    statechart.add_node(node=(counter := CountSimulationTimeSeconds(seconds=0.1)))
    statechart.add_node(node=EndMotion.when_true(node=counter))
    observer = ObserverRecordingLifeCycles(node=counter)
    statechart.state_history.add_observer(observer=observer)
    following = ClientFollowingTheStates(
        world=motion_server.executor.context.world,
        statechart=statechart,
        action_server=motion_server.action_server,
    )
    motion_server.control_loop.inputs.synchronizers.append(following)
    motion_server.action_server.goal_json = json.dumps(
        MotionGoal.from_motion_statechart(
            motion_statechart=statechart,
            client=Sender(node_name="unwatched_client", process_id=0),
        ).to_json()
    )

    motion_server.motion_server.run_idle_cycle()
    following.apply()

    assert (LifeCycleValue.RUNNING, False) in zip(
        observer.life_cycle_states, observer.statechart_ended
    )
    assert observer.statechart_ended[-1]


def test_the_client_follows_a_child_it_chose_once_giskard_runs_it(
    choosing_motion_server: MotionServerFixture,
) -> None:
    """
    The life cycle states of a client that chose a child end equal to those of Giskard.
    """
    goal = ChoosingGoal.ending_when(
        end_node_factory=EndMotion.when_true,
        children=[CountSimulationTimeSeconds(seconds=0.1)],
    )
    choosing = goal.let_a_client_choose(motion_server=choosing_motion_server)

    choosing_motion_server.motion_server.run_idle_cycle()
    deliver(
        publisher=choosing_motion_server.statechart_synchronizer,
        receiver=choosing.client.statechart_synchronizer,
    )

    assert choosing_motion_server.action_server.outcome == GoalOutcome.SUCCEEDED
    assert np.array_equal(
        goal.statechart.life_cycle_state.data,
        choosing_motion_server.executor.statechart.life_cycle_state.data,
    )
