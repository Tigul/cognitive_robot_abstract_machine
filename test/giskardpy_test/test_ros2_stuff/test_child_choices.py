"""
Tests for a running goal whose nodes choose their child on the client, see
:mod:`giskardpy.middleware.ros2.child_choices`.
"""

from __future__ import annotations

from datetime import timedelta

import json
from dataclasses import dataclass

import pytest
from typing_extensions import Callable

from cramph.composites import (
    ChildChooser,
    ChildChooserAccess,
    CompositeNodeChoosingItsChild,
)
from cramph.context import StatechartContext
from cramph.data_types import Framework, LifeCycleValue
from cramph.monitors import CountSimulationTimeSeconds
from cramph.node import StatechartNode
from cramph.statechart import Statechart
from giskardpy.middleware.ros2.action_server import GoalOutcome
from giskardpy.middleware.ros2.child_choices import ChildChoiceClient, StatechartLag
from giskardpy.middleware.ros2.motion_goal import MotionGoal
from giskardpy.middleware.ros2.world_updates import ClientWorldUpdates
from giskardpy.motion_statechart.graph_node import EndMotion
from krrood_synchronization.messages import Sender
from semantic_digital_twin.input_synchronization import InputSynchronizer
from semantic_digital_twin.world import World

from ...cramph_test.dataset.statechart_stream_mimics import (
    SynchronizerPublishingIntoList,
    TickedSynchronizerPublishingIntoList,
)
from ...cramph_test.test_statechart.test_statechart_stream import deliver
from .test_motion_server import (
    CycleWatchingGoalCanceler,
    GoalQueueMimic,
    MotionServerFixture,
    feedback_data,
    motion_server,
)
from .test_world_updates import PublishingSynchronizerMimic

# %% mimics


@dataclass(kw_only=True)
class ChooserAnsweringInTurn(ChildChooser[CompositeNodeChoosingItsChild]):
    """
    Gives the prepared children one after another, then says no child is left.
    """

    children: list[StatechartNode | None]
    """
    The children still to give, in order, None for no child left.
    """

    def choose_child(
        self, *, node: CompositeNodeChoosingItsChild
    ) -> StatechartNode | None:
        if not self.children:
            return None
        return self.children.pop(0)


@dataclass(kw_only=True)
class ClientChoosingFromTheControlLoop(InputSynchronizer):
    """
    Stands in for a client that follows the running goal and chooses the children of its
    nodes on every feedback, from inside the control loop.
    """

    client: ChildChoiceClient | None = None
    """
    Chooses on the client's statechart.
    """

    server_synchronizer: TickedSynchronizerPublishingIntoList | None = None
    """
    Keeps the running statechart in step with the client's.
    """

    action_server: GoalQueueMimic | None = None
    """
    The action server whose feedback is read.
    """

    def apply(self) -> bool:
        client_synchronizer = self.client.statechart_synchronizer
        deliver(publisher=self.server_synchronizer, receiver=client_synchronizer)
        if self.action_server.feedback_messages:
            self.client.answer(
                feedback=feedback_data(self.action_server.feedback_messages[-1])
            )
        deliver(publisher=client_synchronizer, receiver=self.server_synchronizer)
        return False


# %% helpers


def client_world_updates() -> ClientWorldUpdates:
    """
    :return: The world updates of a client whose world published no change and applied
        none of Giskard's.
    """
    return ClientWorldUpdates(world_synchronizer=PublishingSynchronizerMimic())


@dataclass(kw_only=True)
class ChoosingGoal:
    """
    A goal whose root chooses its child, as the client holds it.
    """

    statechart: Statechart
    """
    The client's statechart the goal was built from.
    """

    choosing_node: CompositeNodeChoosingItsChild
    """
    The client's node choosing its child, which the client owns as coraplex.
    """

    chooser: ChooserAnsweringInTurn
    """
    Chooses the children of :attr:`choosing_node`.
    """

    @classmethod
    def ending_when(
        cls,
        *,
        end_node_factory: Callable[..., StatechartNode],
        children: list[StatechartNode | None],
    ) -> ChoosingGoal:
        """
        :param end_node_factory: Builds the node ending the statechart from the
            choosing node.
        :param children: The children the client chooses, in turn.
        :return: A goal running one choosing node until `end_node_factory` ends it.
        """
        chooser = ChooserAnsweringInTurn(children=children)
        context = StatechartContext(world=World())
        context.add_extension(extension=ChildChooserAccess(choosers=[chooser]))
        statechart = Statechart(context=context)
        choosing_node = CompositeNodeChoosingItsChild(
            name="choosing", structuring_framework=Framework.CORAPLEX
        )
        statechart.add_node(node=choosing_node)
        statechart.add_node(node=end_node_factory(node=choosing_node))
        return cls(statechart=statechart, choosing_node=choosing_node, chooser=chooser)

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

    def let_a_client_choose(
        self, *, motion_server: MotionServerFixture
    ) -> ClientChoosingFromTheControlLoop:
        """
        Let a client keeping :attr:`statechart` in step with the goal choose from inside
        the control loop of `motion_server`, and hand it the goal.
        """
        client_synchronizer = SynchronizerPublishingIntoList(
            sender=Sender(node_name="client", process_id=2)
        )
        client_synchronizer.start_synchronizing(statechart=self.statechart)
        choosing = ClientChoosingFromTheControlLoop(
            world=motion_server.executor.context.world,
            client=ChildChoiceClient(
                statechart_synchronizer=client_synchronizer,
                world_updates=client_world_updates(),
                framework=Framework.CORAPLEX,
                lag=StatechartLag(timeout=timedelta(seconds=30)),
            ),
            server_synchronizer=motion_server.statechart_synchronizer,
            action_server=motion_server.action_server,
        )
        motion_server.control_loop.inputs.synchronizers.append(choosing)
        motion_server.action_server.goal_json = self.goal_json()
        return choosing

    def node_on(
        self, *, motion_server: MotionServerFixture
    ) -> CompositeNodeChoosingItsChild:
        """
        :return: The node of the motion server that stands for :attr:`choosing_node`.
        """
        return motion_server.executor.statechart.get_node_by_id(
            node_id=self.choosing_node._node_id
        )


def _cancel_after(motion_server: MotionServerFixture, ticks: int) -> None:
    """
    Cancel the running goal once `ticks` control cycles passed.
    """
    motion_server.control_loop.inputs.synchronizers.append(
        CycleWatchingGoalCanceler(
            world=motion_server.executor.context.world,
            cycle_counter=motion_server.cycle_counter,
            action_server=motion_server.action_server,
            ticks_until_cancel=ticks,
        )
    )


@pytest.fixture()
def choosing_motion_server(motion_server: MotionServerFixture) -> MotionServerFixture:
    """
    :return: A motion server running as giskardpy, which has no chooser of its own, as
        Giskard does.
    """
    motion_server.executor.context.framework = Framework.GISKARDPY
    motion_server.executor.context.add_extension(
        extension=ChildChooserAccess(choosers=[])
    )
    return motion_server


# %% the server runs what the client chooses


def test_a_child_the_client_chooses_runs_and_the_goal_succeeds(
    choosing_motion_server: MotionServerFixture,
) -> None:
    server = choosing_motion_server
    child = CountSimulationTimeSeconds(seconds=0.1)
    goal = ChoosingGoal.ending_when(
        end_node_factory=EndMotion.when_true, children=[child]
    )
    goal.let_a_client_choose(motion_server=server)

    server.motion_server.run_idle_cycle()

    assert server.action_server.outcome == GoalOutcome.SUCCEEDED
    server_node = goal.node_on(motion_server=server)
    assert [type(node) for node in server_node.children] == [type(child)]
    assert server_node.life_cycle_state == LifeCycleValue.SUCCEEDED


def test_a_node_the_client_owns_waits_for_its_choice(
    choosing_motion_server: MotionServerFixture,
) -> None:
    """
    Giskard has no chooser, so choosing on Giskard would abort the goal.
    """
    server = choosing_motion_server
    goal = ChoosingGoal.ending_when(end_node_factory=EndMotion.when_true, children=[])
    _cancel_after(server, ticks=3)
    server.action_server.goal_json = goal.goal_json()

    server.motion_server.run_idle_cycle()

    assert server.action_server.outcome == GoalOutcome.CANCELED
    assert goal.node_on(motion_server=server).is_waiting_for_a_child


def test_no_child_left_fails_the_node(
    choosing_motion_server: MotionServerFixture,
) -> None:
    server = choosing_motion_server
    goal = ChoosingGoal.ending_when(
        end_node_factory=EndMotion.when_failed, children=[None]
    )
    goal.let_a_client_choose(motion_server=server)

    server.motion_server.run_idle_cycle()

    assert server.action_server.outcome == GoalOutcome.SUCCEEDED
    server_node = goal.node_on(motion_server=server)
    assert server_node.children == []
    assert server_node.life_cycle_state == LifeCycleValue.FAILED
