"""
Tests for a statechart whose nodes are ticked partly by Giskard and partly by a peer
that offered it, each applying the updates of the other before its tick, see
:class:`~cramph.statechart_stream.TickedStatechartSynchronizer`.
"""

from __future__ import annotations

import json
from dataclasses import dataclass

import numpy as np
import pytest
from typing_extensions import Callable

from cramph.composites import ChildChooserAccess, CompositeNodeChoosingItsChild
from cramph.context import StatechartContext
from cramph.data_types import Framework, LifeCycleValue, ObservationStateValue
from cramph.executor import StatechartExecutor
from cramph.monitors import CountSimulationTimeSeconds
from cramph.node import StatechartNode
from cramph.statechart import Statechart
from giskardpy.middleware.ros2.action_server import GoalOutcome
from giskardpy.middleware.ros2.motion_goal import MotionGoal
from giskardpy.motion_statechart.graph_node import EndMotion
from cramph.statechart_run import StatechartRunEnd, StatechartRunMailbox
from krrood_synchronization.messages import Sender
from semantic_digital_twin.input_synchronization import InputSynchronizer
from semantic_digital_twin.world import World

from ...cramph_test.dataset.statechart_stream_mimics import (
    TickedSynchronizerPublishingIntoList,
)
from ...cramph_test.test_statechart.test_composite_node_choosing_its_child import (
    ChooserAnsweringInTurn,
)
from ...cramph_test.test_statechart.test_statechart_stream import deliver
from .test_motion_server import (
    CycleWatchingGoalCanceler,
    MotionServerFixture,
    answer_of,
    motion_server,
)

# %% mimics


@dataclass(kw_only=True)
class ClientPeerTickingFromTheControlLoop(InputSynchronizer):
    """
    Stands in for the peer that offered a statechart, ticking its own nodes once per
    control cycle of Giskard, taking over Giskard's updates before its tick and handing
    over its own after it.
    """

    executor: StatechartExecutor | None = None
    """
    Ticks the client's nodes.
    """

    synchronizer: TickedSynchronizerPublishingIntoList | None = None
    """
    Keeps the client's copy in step with Giskard's.
    """

    server_synchronizer: TickedSynchronizerPublishingIntoList | None = None
    """
    Keeps Giskard's copy in step with the client's.
    """

    def apply(self) -> bool:
        deliver(publisher=self.server_synchronizer, receiver=self.synchronizer)
        self.executor.tick()
        deliver(publisher=self.synchronizer, receiver=self.server_synchronizer)
        return False


# %% helpers


@dataclass(kw_only=True)
class PlanSideTicking:
    """
    The plan side of a run it offered to Giskard, ticking its own nodes.
    """

    client_peer: ClientPeerTickingFromTheControlLoop
    """
    Ticks the nodes of the plan side.
    """

    mailbox: StatechartRunMailbox
    """
    What the plan side receives about the run.
    """

    def ended_without_error(self, *, motion_server: MotionServerFixture) -> bool:
        """
        :return: Whether Giskard ended its run without an error.
        """
        return (
            answer_of(
                mailbox=self.mailbox,
                message_type=StatechartRunEnd,
                motion_server=motion_server,
            )
            is None
        )


@dataclass(kw_only=True)
class PeerGoal:
    """
    A goal whose root chooses its child and is ticked by the client, as the client holds
    it.
    """

    statechart: Statechart
    """
    The client's statechart the goal was built from.
    """

    choosing_node: CompositeNodeChoosingItsChild
    """
    The client's node choosing its child.
    """

    @classmethod
    def ending_when(
        cls,
        *,
        end_node_factory: Callable[..., StatechartNode],
        children: list[StatechartNode | None],
    ) -> PeerGoal:
        """
        :param end_node_factory: Builds the node ending the statechart from the
            choosing node.
        :param children: The children the client chooses, in turn.
        :return: A goal running one choosing node, which coraplex ticks, until
            `end_node_factory` ends it.
        """
        context = StatechartContext(world=World(), framework=Framework.CORAPLEX)
        context.add_extension(
            extension=ChildChooserAccess(
                choosers=[ChooserAnsweringInTurn(children=children)]
            )
        )
        statechart = Statechart(context=context)
        choosing_node = CompositeNodeChoosingItsChild(name="choosing")
        statechart.add_node(node=choosing_node)
        statechart.add_node(node=end_node_factory(node=choosing_node))
        statechart.name_ticking_framework(framework=Framework.CORAPLEX)
        return cls(statechart=statechart, choosing_node=choosing_node)

    def goal_json(self) -> str:
        """
        :return: The json of a goal asking for :attr:`statechart`, from a client no check
            recognizes.
        """
        return json.dumps(
            MotionGoal.from_motion_statechart(
                motion_statechart=self.statechart,
                client=Sender(node_name="unwatched_client", process_id=0),
            ).to_json()
        )

    def offer_and_tick_on_the_plan_side(
        self, *, motion_server: MotionServerFixture
    ) -> PlanSideTicking:
        """
        Compile :attr:`statechart` on the plan side, offer it to `motion_server`, and
        let the plan side tick from inside the control loop of `motion_server`.
        """
        synchronizer = TickedSynchronizerPublishingIntoList(
            sender=motion_server.plan_side.sender
        )
        executor = StatechartExecutor(
            context=self.statechart.context, extensions=[synchronizer]
        )
        executor.compile(statechart=self.statechart)
        mailbox = motion_server.plan_side.offer(
            statechart=self.statechart,
            statechart_position=synchronizer.mark_handed_over(),
        )
        client_peer = ClientPeerTickingFromTheControlLoop(
            world=motion_server.executor.context.world,
            executor=executor,
            synchronizer=synchronizer,
            server_synchronizer=motion_server.statechart_synchronizer,
        )
        motion_server.control_loop.inputs.synchronizers.append(client_peer)
        return PlanSideTicking(client_peer=client_peer, mailbox=mailbox)

    def node_on(
        self, *, motion_server: MotionServerFixture
    ) -> CompositeNodeChoosingItsChild:
        """
        :return: The node of the motion server that stands for :attr:`choosing_node`.
        """
        return motion_server.executor.statechart.get_node_by_id(
            node_id=self.choosing_node._node_id
        )


def motion_lasting(*, seconds: float) -> CountSimulationTimeSeconds:
    """
    :return: A node that Giskard ticks and that succeeds after `seconds`.
    """
    return CountSimulationTimeSeconds(
        seconds=seconds, ticking_framework=Framework.GISKARDPY
    )


@pytest.fixture()
def giskard_motion_server(motion_server: MotionServerFixture) -> MotionServerFixture:
    """
    :return: A motion server running as giskardpy, as Giskard does.
    """
    motion_server.executor.context.framework = Framework.GISKARDPY
    return motion_server


# %% Giskard runs what the client peer chooses


def test_a_child_the_client_peer_chooses_runs_on_giskard_and_the_goal_succeeds(
    giskard_motion_server: MotionServerFixture,
) -> None:
    server = giskard_motion_server
    child = motion_lasting(seconds=0.1)
    goal = PeerGoal.ending_when(end_node_factory=EndMotion.when_true, children=[child])
    plan_side = goal.offer_and_tick_on_the_plan_side(motion_server=server)

    server.motion_server.run_idle_cycle()

    assert plan_side.ended_without_error(motion_server=server)
    server_node = goal.node_on(motion_server=server)
    assert [type(node) for node in server_node.children] == [type(child)]
    assert (
        server.executor.statechart.last_observation_state[server_node.children[0]]
        == ObservationStateValue.TRUE
    )
    assert server_node.life_cycle_state == LifeCycleValue.SUCCEEDED


def test_both_peers_end_in_the_same_life_cycle_states(
    giskard_motion_server: MotionServerFixture,
) -> None:
    server = giskard_motion_server
    goal = PeerGoal.ending_when(
        end_node_factory=EndMotion.when_true, children=[motion_lasting(seconds=0.1)]
    )
    plan_side = goal.offer_and_tick_on_the_plan_side(motion_server=server)

    server.motion_server.run_idle_cycle()
    plan_side.client_peer.apply()

    assert np.array_equal(
        goal.statechart.life_cycle_state.data,
        server.executor.statechart.life_cycle_state.data,
    )


def test_giskard_leaves_a_node_the_client_peer_ticks_to_it(
    giskard_motion_server: MotionServerFixture,
) -> None:
    """
    Giskard has no chooser, and never starts a node another framework ticks.
    """
    server = giskard_motion_server
    goal = PeerGoal.ending_when(end_node_factory=EndMotion.when_true, children=[])
    server.control_loop.inputs.synchronizers.append(
        CycleWatchingGoalCanceler(
            world=server.executor.context.world,
            cycle_counter=server.cycle_counter,
            action_server=server.action_server,
            ticks_until_cancel=3,
        )
    )
    server.action_server.goal_json = goal.goal_json()

    server.motion_server.run_idle_cycle()

    assert server.action_server.outcome == GoalOutcome.CANCELED
    assert (
        goal.node_on(motion_server=server).life_cycle_state
        == LifeCycleValue.NOT_STARTED
    )


def test_no_child_left_fails_the_node_on_both_peers(
    giskard_motion_server: MotionServerFixture,
) -> None:
    server = giskard_motion_server
    goal = PeerGoal.ending_when(end_node_factory=EndMotion.when_failed, children=[None])
    plan_side = goal.offer_and_tick_on_the_plan_side(motion_server=server)

    server.motion_server.run_idle_cycle()

    assert plan_side.ended_without_error(motion_server=server)
    server_node = goal.node_on(motion_server=server)
    assert server_node.children == []
    assert server_node.life_cycle_state == LifeCycleValue.FAILED
    assert goal.choosing_node.life_cycle_state == LifeCycleValue.FAILED
