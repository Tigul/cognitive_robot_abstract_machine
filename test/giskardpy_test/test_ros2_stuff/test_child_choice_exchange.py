"""
Tests for choosing the children of the nodes of a running statechart on the client's
copy of it, see :mod:`giskardpy.middleware.ros2.child_choices`, without a ROS graph.
"""

from __future__ import annotations

import json
from dataclasses import dataclass, field
from datetime import timedelta

import pytest
from typing_extensions import Any

from cramph.composites import (
    ChildChooser,
    ChildChooserAccess,
    CompositeNodeChoosingItsChild,
    Parallel,
    Sequence,
)
from cramph.context import StatechartContext
from cramph.data_types import Framework, LifeCycleValue, ObservationStateValue
from cramph.executor import StatechartExecutor
from cramph.monitors import CountTicks
from cramph.node import StatechartNode
from cramph.nodes_for_testing import NodeSucceedingOnObservingTrue
from cramph.reported_statechart import ReportedStatechart, StatechartPayloadKey
from cramph.statechart import Statechart
from giskardpy.middleware.ros2.child_choices import ChildChoiceClient, StatechartLag
from giskardpy.middleware.ros2.exceptions import GiskardWorldUpdateNotReceivedError
from giskardpy.middleware.ros2.feedback_publisher import ActionFeedbackPublisher
from giskardpy.middleware.ros2.world_updates import (
    ClientWorldUpdates,
    OutgoingWorldUpdates,
)
from krrood_synchronization.messages import Sender
from semantic_digital_twin.world import World

from ...cramph_test.dataset.statechart_stream_mimics import (
    SynchronizerPublishingIntoList,
    TickedSynchronizerPublishingIntoList,
)
from ...cramph_test.test_statechart.test_statechart_stream import deliver
from .test_client_presence import SteppingClock
from .test_motion_server import (
    PublicationProgressMimic,
    giskard_node_states_publisher,
    giskard_statechart_synchronizer,
)
from .test_world_updates import PublishingSynchronizerMimic

# %% mimics


@dataclass(kw_only=True)
class ActionServerRunningOneGoal:
    """
    Stands in for the action server while one goal runs.
    """

    goal_id: int = 0
    """
    The goal that is running.
    """

    sent_feedback: list[Any] = field(default_factory=list)
    """
    Every feedback message that was sent.
    """

    def send_feedback(self, *, message: Any) -> None:
        self.sent_feedback.append(message)


@dataclass(kw_only=True)
class ChooserGivingAFreshChild(ChildChooser[CompositeNodeChoosingItsChild]):
    """
    Gives every node that asks a new child that succeeds on the tick after it starts.
    """

    given_children: int = 0
    """
    How many children were given so far.
    """

    def choose_child(
        self, *, node: CompositeNodeChoosingItsChild
    ) -> StatechartNode | None:
        self.given_children += 1
        return _node_succeeding_at_once(f"child {self.given_children}")


@dataclass(kw_only=True)
class ChooserGivingUpOnItsFirstChild(ChooserGivingAFreshChild):
    """
    Gives a child that never ends on its own first, with a failure monitor giving up on
    it after a few ticks, and a fresh child that succeeds at once after that.
    """

    def choose_child(
        self, *, node: CompositeNodeChoosingItsChild
    ) -> StatechartNode | None:
        if self.given_children > 0:
            return super().choose_child(node=node)
        self.given_children += 1
        return NodeSucceedingOnObservingTrue(
            name="undecided", observation=ObservationStateValue.UNKNOWN
        )

    def failure_monitors_for(
        self,
        *,
        node: CompositeNodeChoosingItsChild,
        child: StatechartNode,
    ) -> list[StatechartNode]:
        if child.name != "undecided":
            return []
        return [CountTicks(name="timeout", ticks=2)]


@dataclass(kw_only=True)
class ChooserHandingOverOneChild(ChildChooser[CompositeNodeChoosingItsChild]):
    """
    Gives the one child it was prepared with, with the failure monitors prepared for it.
    """

    child: StatechartNode
    """
    The child it gives.
    """

    failure_monitors: list[StatechartNode] = field(default_factory=list)
    """
    The failure monitors it gives with :attr:`child`.
    """

    def choose_child(
        self, *, node: CompositeNodeChoosingItsChild
    ) -> StatechartNode | None:
        return self.child

    def failure_monitors_for(
        self,
        *,
        node: CompositeNodeChoosingItsChild,
        child: StatechartNode,
    ) -> list[StatechartNode]:
        return self.failure_monitors


@dataclass(kw_only=True)
class ChooserGivingAParallelOfBranchesThatChose(ChooserGivingAFreshChild):
    """
    Gives the node starting first a parallel of choosing nodes, each of which chose its
    first child before the parallel is sent, the way the statements of a parallel
    grounded together arrive, and every other node a fresh child that succeeds at once.
    """

    first_children: list[StatechartNode] = field(
        default_factory=lambda: [
            _node_succeeding_at_once("first child of branch 0"),
            _node_succeeding_at_once("first child of branch 1"),
        ]
    )
    """
    The child each branch chose before it was sent, one branch per child.
    """

    failure_monitors_of_first_children: list[list[StatechartNode]] = field(
        default_factory=lambda: [[], []]
    )
    """
    The failure monitors of each of :attr:`first_children`.
    """

    def choose_child(
        self, *, node: CompositeNodeChoosingItsChild
    ) -> StatechartNode | None:
        if node.name != "starting first":
            return super().choose_child(node=node)
        branches = [
            CompositeNodeChoosingItsChild(name=f"branch {position}")
            for position in range(len(self.first_children))
        ]
        return Sequence(nodes=[Parallel(nodes=branches)])

    def prepare_chosen_child(
        self,
        *,
        node: CompositeNodeChoosingItsChild,
        child: StatechartNode,
    ) -> None:
        if node.name != "starting first":
            return
        [parallel] = child.nodes
        for branch, first_child, failure_monitors in zip(
            parallel.nodes,
            self.first_children,
            self.failure_monitors_of_first_children,
        ):
            branch.choose_child_with(
                chooser=ChooserHandingOverOneChild(
                    child=first_child, failure_monitors=failure_monitors
                )
            )


# %% helpers


def _node_succeeding_at_once(name: str) -> NodeSucceedingOnObservingTrue:
    """
    :return: A node that succeeds on the tick after it starts.
    """
    return NodeSucceedingOnObservingTrue(
        name=name, observation=ObservationStateValue.TRUE
    )


@dataclass(kw_only=True)
class TwoChoosingNodes:
    """
    A statechart in which the choosing node with the higher index starts first.
    """

    statechart: Statechart
    """
    The statechart holding the nodes.
    """

    starting_late: CompositeNodeChoosingItsChild
    """
    The choosing node with the lower index, starting once :attr:`delay` succeeded.
    """

    starting_first: CompositeNodeChoosingItsChild
    """
    The choosing node with the higher index, starting with the statechart.
    """

    delay: NodeSucceedingOnObservingTrue
    """
    Succeeds on the tick after the statechart started.
    """

    @classmethod
    def in_context(cls, *, context: StatechartContext) -> TwoChoosingNodes:
        """
        :param context: The context the statechart is built in.
        """
        statechart = Statechart(context=context)
        starting_late = CompositeNodeChoosingItsChild(name="starting late")
        starting_first = CompositeNodeChoosingItsChild(name="starting first")
        delay = _node_succeeding_at_once("delay")
        statechart.add_nodes(nodes=[starting_late, starting_first, delay])
        starting_late.start_condition = delay.is_succeeded
        return cls(
            statechart=statechart,
            starting_late=starting_late,
            starting_first=starting_first,
            delay=delay,
        )

    def copy_in_context(self, *, context: StatechartContext) -> TwoChoosingNodes:
        """
        :param context: The context the copy is read in.
        :return: A copy of these nodes, read from the document of :attr:`statechart`
            after a trip through a JSON string, as Giskard reads a goal.
        """
        statechart = Statechart.from_json(
            data=json.loads(json.dumps(self.statechart.to_json())), context=context
        )
        copied_by_name = {node.name: node for node in statechart.nodes}
        return TwoChoosingNodes(
            statechart=statechart,
            starting_late=copied_by_name[self.starting_late.name],
            starting_first=copied_by_name[self.starting_first.name],
            delay=copied_by_name[self.delay.name],
        )


@dataclass(kw_only=True)
class ClientAndRunningStatechart:
    """
    A client holding a statechart and the copy of it that runs elsewhere, each kept in
    step with the other by a synchronizer.
    """

    action_server: ActionServerRunningOneGoal = field(
        default_factory=ActionServerRunningOneGoal
    )
    """
    Sends the feedback of the running statechart.
    """

    client_chooser: ChildChooser = field(default_factory=ChooserGivingAFreshChild)
    """
    Chooses the children on the client's copy.
    """

    running_side_publications: PublicationProgressMimic = field(
        default_factory=PublicationProgressMimic
    )
    """
    Publishes the changes of the running side's world.
    """

    client_world_updates: ClientWorldUpdates = field(
        default_factory=lambda: ClientWorldUpdates(
            world_synchronizer=PublishingSynchronizerMimic()
        )
    )
    """
    Tells how far the client's world caught up with the changes of the running side.
    """

    running_synchronizer: TickedSynchronizerPublishingIntoList = field(
        default_factory=giskard_statechart_synchronizer
    )
    """
    Keeps the running statechart in step with the client's.
    """

    client_synchronizer: SynchronizerPublishingIntoList = field(
        default_factory=lambda: SynchronizerPublishingIntoList(
            sender=Sender(node_name="client", process_id=0)
        )
    )
    """
    Keeps the client's statechart in step with the running one.
    """

    outgoing_world_updates: OutgoingWorldUpdates = field(init=False)
    """
    Tells which changes of the running side's world its goal published.
    """

    feedback_publisher: ActionFeedbackPublisher = field(init=False)
    """
    Reports the running statechart to the client.
    """

    executor: StatechartExecutor = field(init=False)
    """
    Ticks the running statechart.
    """

    copy: TwoChoosingNodes = field(init=False)
    """
    The client's statechart, whose nodes choosing their child the client owns.
    """

    running: TwoChoosingNodes = field(init=False)
    """
    The statechart that runs, read from the document of :attr:`copy`.
    """

    client: ChildChoiceClient = field(init=False)
    """
    Chooses on the client's statechart.
    """

    def __post_init__(self) -> None:
        """
        Build the client's statechart, owning its choosing nodes as coraplex, and the
        running one in a context of giskardpy that has no chooser.
        """
        client_context = StatechartContext(world=World())
        client_context.add_extension(
            extension=ChildChooserAccess(choosers=[self.client_chooser])
        )
        self.copy = TwoChoosingNodes.in_context(context=client_context)
        self.copy.statechart.claim_choosing_nodes(framework=Framework.CORAPLEX)
        self.client_synchronizer.start_synchronizing(statechart=self.copy.statechart)
        self.client = ChildChoiceClient(
            statechart_synchronizer=self.client_synchronizer,
            world_updates=self.client_world_updates,
            framework=Framework.CORAPLEX,
            lag=StatechartLag(timeout=timedelta(seconds=30)),
        )

        running_context = StatechartContext(
            world=World(), framework=Framework.GISKARDPY
        )
        running_context.add_extension(extension=ChildChooserAccess(choosers=[]))
        self.running = self.copy.copy_in_context(context=running_context)
        self.executor = StatechartExecutor(
            context=running_context, extensions=[self.running_synchronizer]
        )
        self.outgoing_world_updates = OutgoingWorldUpdates(
            world_synchronizer=self.running_side_publications
        )
        self.feedback_publisher = ActionFeedbackPublisher(
            executor=self.executor,
            action_server=self.action_server,
            outgoing_world_updates=self.outgoing_world_updates,
            node_states_publisher=giskard_node_states_publisher(),
            statechart_synchronizer=self.running_synchronizer,
        )

    def start(self) -> None:
        """
        Accept the running statechart as a goal and compile it, which starts it, and
        publish the states its first tick reached, as the next tick would.
        """
        self.outgoing_world_updates.start_goal()
        self.executor.compile(statechart=self.running.statechart)
        self.running_synchronizer.publish_changes(tick_count=self.executor.tick_count)

    def let_the_client_catch_up(self) -> None:
        """
        Let every change the running side published so far reach the client's world.
        """
        self.client_world_updates.world_synchronizer.applied_sequence_number = (
            self.running_side_publications.published_sequence_number
        )

    def let_the_client_answer(self) -> list[str]:
        """
        Hand the updates and the feedback of the running statechart to the client, as
        the JSON that travels between them, and the client's updates back.

        :return: The names of the nodes of the client's statechart whose choice the
            client made, in the order they joined it.
        """
        deliver(publisher=self.running_synchronizer, receiver=self.client_synchronizer)
        choosing_nodes = self.copy.statechart.get_nodes_by_type(
            node_type=CompositeNodeChoosingItsChild
        )
        choices_before = {
            node: (len(node.chosen_children), node.ran_out_of_children)
            for node in choosing_nodes
        }
        feedback = self.feedback_publisher.create_states()
        feedback[StatechartPayloadKey.GOAL_ID] = self.action_server.goal_id
        self.client.answer(feedback=json.loads(json.dumps(feedback)))
        deliver(publisher=self.client_synchronizer, receiver=self.running_synchronizer)
        return [
            node.name
            for node in choosing_nodes
            if (len(node.chosen_children), node.ran_out_of_children)
            != choices_before[node]
        ]

    def run(self, *, ticks: int) -> None:
        """
        Let the client answer and the running side tick `ticks` times.
        """
        for _ in range(ticks):
            self.let_the_client_answer()
            self.executor.tick()


@pytest.fixture()
def exchange_before_start() -> ClientAndRunningStatechart:
    """
    :return: A statechart that is about to run and a client choosing the children of
        its nodes.
    """
    return ClientAndRunningStatechart()


@pytest.fixture()
def exchange(
    exchange_before_start: ClientAndRunningStatechart,
) -> ClientAndRunningStatechart:
    """
    :return: A running statechart and a client choosing the children of its nodes.
    """
    exchange_before_start.start()
    return exchange_before_start


def _names_of(nodes: list[StatechartNode]) -> list[str]:
    """
    :return: The name of every node of `nodes`, in order.
    """
    return [node.name for node in nodes]


# %% the running side runs what the client chose


def test_the_running_side_holds_the_children_the_client_chose(
    exchange: ClientAndRunningStatechart,
) -> None:
    exchange.run(ticks=5)

    assert _names_of(exchange.running.statechart.nodes) == _names_of(
        exchange.copy.statechart.nodes
    )
    assert _names_of(exchange.running.starting_first.chosen_children) == _names_of(
        exchange.copy.starting_first.chosen_children
    )
    assert _names_of(exchange.running.starting_late.chosen_children) == _names_of(
        exchange.copy.starting_late.chosen_children
    )


def test_the_running_side_runs_the_children_the_client_chose(
    exchange: ClientAndRunningStatechart,
) -> None:
    exchange.run(ticks=8)

    assert [
        exchange.running.starting_first.life_cycle_state,
        exchange.running.starting_late.life_cycle_state,
    ] == [LifeCycleValue.SUCCEEDED, LifeCycleValue.SUCCEEDED]


def test_the_running_side_leaves_the_choice_to_the_client(
    exchange: ClientAndRunningStatechart,
) -> None:
    """
    The running side has no chooser, so choosing there would raise.
    """
    for _ in range(3):
        exchange.executor.tick()

    assert exchange.running.starting_first.is_waiting_for_a_child


def test_the_client_chooses_for_a_waiting_node_once(
    exchange: ClientAndRunningStatechart,
) -> None:
    """
    The feedback repeats while the running side has not applied the choice yet.
    """
    first_answer = exchange.let_the_client_answer()
    repeated_answer = exchange.let_the_client_answer()

    assert first_answer == [exchange.copy.starting_first.name]
    assert repeated_answer == []


# %% the failure monitors of a child travel with it


def test_the_running_side_gives_up_on_a_child_the_client_handed_failure_monitors() -> (
    None
):
    exchange = ClientAndRunningStatechart(
        client_chooser=ChooserGivingUpOnItsFirstChild()
    )
    exchange.start()

    exchange.run(ticks=10)

    choosing_node = exchange.running.starting_first
    undecided, succeeding = choosing_node.chosen_children
    assert undecided.life_cycle_state == LifeCycleValue.FAILED
    assert [monitor.name for monitor in choosing_node.failure_reasons] == ["timeout"]
    assert succeeding.life_cycle_state == LifeCycleValue.SUCCEEDED


# %% the client chooses on the changes the running side published


def test_the_client_chooses_only_once_its_world_holds_the_changes_of_the_goal(
    exchange: ClientAndRunningStatechart,
) -> None:
    """
    A choice reads the client's world, which learns of a change of the running side, a
    body attached to a gripper, say, on another channel than the statechart's.
    """
    exchange.running_side_publications.publish_one_update()

    answered_before_catching_up = exchange.let_the_client_answer()
    exchange.let_the_client_catch_up()
    answered = exchange.let_the_client_answer()

    assert answered_before_catching_up == []
    assert answered == [exchange.copy.starting_first.name]


def test_the_client_does_not_wait_for_changes_published_before_the_goal(
    exchange_before_start: ClientAndRunningStatechart,
) -> None:
    """
    A client that fetched the world instead of receiving these changes would never catch
    up with them.
    """
    exchange = exchange_before_start
    exchange.running_side_publications.publish_one_update()
    exchange.start()

    answered = exchange.let_the_client_answer()

    assert answered == [exchange.copy.starting_first.name]


def test_a_client_whose_world_does_not_catch_up_reports_it(
    exchange: ClientAndRunningStatechart,
) -> None:
    exchange.client_world_updates.timeout = timedelta(0)
    exchange.running_side_publications.publish_one_update()

    with pytest.raises(GiskardWorldUpdateNotReceivedError) as raised:
        exchange.let_the_client_answer()

    assert raised.value.awaited_sequence_number == (
        exchange.running_side_publications.published_sequence_number
    )


def test_a_client_catching_up_just_behind_the_running_side_keeps_waiting(
    exchange: ClientAndRunningStatechart,
) -> None:
    """
    The running side keeps publishing while the client catches up, so each feedback can
    name a change the client has not applied yet although none of them is lost.
    """
    clock = SteppingClock()
    exchange.client_world_updates.clock = clock
    for _ in range(3):
        exchange.running_side_publications.publish_one_update()
        assert exchange.let_the_client_answer() == []
        exchange.let_the_client_catch_up()
        clock.advance(seconds=exchange.client_world_updates.timeout.total_seconds() / 2)

    answered = exchange.let_the_client_answer()

    assert answered == [exchange.copy.starting_first.name]


def test_a_change_that_never_reaches_the_client_is_reported_while_later_ones_follow(
    exchange: ClientAndRunningStatechart,
) -> None:
    clock = SteppingClock()
    exchange.client_world_updates.clock = clock
    exchange.running_side_publications.publish_one_update()
    lost_change = exchange.running_side_publications.published_sequence_number
    exchange.let_the_client_answer()
    clock.advance(seconds=exchange.client_world_updates.timeout.total_seconds() / 2)
    exchange.running_side_publications.publish_one_update()
    exchange.let_the_client_answer()
    clock.advance(seconds=exchange.client_world_updates.timeout.total_seconds() / 2)
    exchange.running_side_publications.publish_one_update()

    with pytest.raises(GiskardWorldUpdateNotReceivedError) as raised:
        exchange.let_the_client_answer()

    assert raised.value.awaited_sequence_number == lost_change


def test_the_client_does_not_wait_for_changes_while_no_node_of_it_waits(
    exchange: ClientAndRunningStatechart,
) -> None:
    """
    Only a choice reads the client's world, so a feedback arriving while no node waits
    for a child does not need it to be up to date.
    """
    exchange.let_the_client_answer()
    exchange.client_world_updates.timeout = timedelta(0)
    exchange.running_side_publications.publish_one_update()

    assert exchange.let_the_client_answer() == []


# %% a node waiting for a child is asked about again


def test_the_running_side_asks_again_while_a_node_waits_for_a_child(
    exchange: ClientAndRunningStatechart,
) -> None:
    """
    A client that could not choose yet is only asked again by another feedback, which is
    otherwise sent only when the states change.
    """
    exchange.feedback_publisher.child_request_repeat_period = 0.0

    exchange.feedback_publisher.publish_if_changed()
    exchange.feedback_publisher.publish_if_changed()

    assert len(exchange.action_server.sent_feedback) == 2


def test_the_running_side_asks_again_only_once_the_repeat_period_passed(
    exchange: ClientAndRunningStatechart,
) -> None:
    exchange.feedback_publisher.child_request_repeat_period = 60.0

    exchange.feedback_publisher.publish_if_changed()
    exchange.feedback_publisher.publish_if_changed()

    assert len(exchange.action_server.sent_feedback) == 1


def test_the_running_side_repeats_nothing_while_no_node_waits_for_a_child() -> None:
    """
    Without a node waiting for a child, unchanged states are reported only once.
    """
    action_server = ActionServerRunningOneGoal()
    executor = StatechartExecutor(context=StatechartContext(world=World()))
    statechart = Statechart(context=executor.context)
    statechart.add_node(
        node=NodeSucceedingOnObservingTrue(
            name="undecided", observation=ObservationStateValue.UNKNOWN
        )
    )
    executor.compile(statechart=statechart)
    feedback_publisher = ActionFeedbackPublisher(
        executor=executor,
        action_server=action_server,
        outgoing_world_updates=OutgoingWorldUpdates(
            world_synchronizer=PublicationProgressMimic()
        ),
        node_states_publisher=giskard_node_states_publisher(),
        statechart_synchronizer=giskard_statechart_synchronizer(),
        child_request_repeat_period=0.0,
    )

    feedback_publisher.publish_if_changed()
    feedback_publisher.publish_if_changed()

    assert len(action_server.sent_feedback) == 1


# %% the statechart rebuilt from the feedback


def statechart_rebuilt_from_the_feedback(
    *, exchange: ClientAndRunningStatechart
) -> Statechart:
    """
    Reports the structure, lets both nodes take their child and reports again.

    :return: The statechart rebuilt from every feedback sent.
    """
    exchange.feedback_publisher.publish_structure()
    exchange.run(ticks=3)
    exchange.feedback_publisher.publish()

    reported_statechart = ReportedStatechart()
    for message in exchange.action_server.sent_feedback:
        reported_statechart.take_over(payload=json.loads(message.feedback))
    return reported_statechart.statechart


def test_the_statechart_rebuilt_from_the_feedback_holds_the_children_that_joined(
    exchange: ClientAndRunningStatechart,
) -> None:
    """
    The children both nodes took join the rebuilt statechart in the same order.
    """
    rebuilt_statechart = statechart_rebuilt_from_the_feedback(exchange=exchange)

    assert _names_of(rebuilt_statechart.nodes) == _names_of(
        exchange.running.statechart.nodes
    )


def test_the_statechart_rebuilt_from_the_feedback_reads_the_conditions_of_the_running_one(
    exchange: ClientAndRunningStatechart,
) -> None:
    """
    Taking a child also changes the conditions of nodes that joined before it, such as
    the node that took it.
    """
    rebuilt_statechart = statechart_rebuilt_from_the_feedback(exchange=exchange)

    assert [
        [str(condition) for condition in node.conditions]
        for node in rebuilt_statechart.nodes
    ] == [
        [str(condition) for condition in node.conditions]
        for node in exchange.running.statechart.nodes
    ]


# %% a parallel arriving with the children of its branches chosen


def _run_reporting_the_waiting_nodes(
    exchange: ClientAndRunningStatechart, ticks: int
) -> set[str]:
    """
    Let the client answer and the running side tick `ticks` times.

    :return: The names of every node of the running side that waited for a child of the
        client before a tick.
    """
    reported = set()
    for _ in range(ticks):
        reported |= set(
            _names_of(
                exchange.running.statechart.nodes_waiting_for_a_child(
                    structure_owner=Framework.CORAPLEX
                )
            )
        )
        exchange.let_the_client_answer()
        exchange.executor.tick()
    return reported


def _running_node_named(
    exchange: ClientAndRunningStatechart, name: str
) -> StatechartNode:
    """
    :return: The node of the running side called `name`.
    """
    [node] = [node for node in exchange.running.statechart.nodes if node.name == name]
    return node


def test_branches_that_chose_before_they_were_sent_start_together_unasked() -> None:
    """
    The branches of a parallel arrive with their children chosen, so none of them waits
    for the client, and their children start on the tick the parallel starts.
    """
    chooser = ChooserGivingAParallelOfBranchesThatChose()
    exchange = ClientAndRunningStatechart(client_chooser=chooser)
    exchange.start()

    reported = _run_reporting_the_waiting_nodes(exchange, ticks=10)

    branches = [_running_node_named(exchange, f"branch {i}") for i in range(2)]
    assert [
        [child.name for child in branch.chosen_children] for branch in branches
    ] == [[child.name] for child in chooser.first_children]
    assert reported.isdisjoint(branch.name for branch in branches)
    history = exchange.running.statechart.state_history
    start_ticks = {
        history.get_current_run_ticks_of_node(node=branch.latest_child).start_tick
        for branch in branches
    }
    assert len(start_ticks) == 1


def test_only_the_branch_whose_child_failed_waits_for_a_new_one() -> None:
    chooser = ChooserGivingAParallelOfBranchesThatChose(
        first_children=[
            NodeSucceedingOnObservingTrue(
                name="undecided", observation=ObservationStateValue.UNKNOWN
            ),
            _node_succeeding_at_once("first child of branch 1"),
        ],
        failure_monitors_of_first_children=[
            [CountTicks(name="timeout", ticks=2)],
            [],
        ],
    )
    exchange = ClientAndRunningStatechart(client_chooser=chooser)
    exchange.start()

    reported = _run_reporting_the_waiting_nodes(exchange, ticks=15)

    failed_branch = _running_node_named(exchange, "branch 0")
    undecided, chosen_again = failed_branch.chosen_children
    assert "branch 0" in reported
    assert "branch 1" not in reported
    assert undecided.life_cycle_state == LifeCycleValue.FAILED
    assert chosen_again.life_cycle_state == LifeCycleValue.SUCCEEDED


# %% one choice handing the branches beside it their children


@dataclass(kw_only=True)
class ChooserGroundingTheBranchesTogether(ChooserGivingAFreshChild):
    """
    Gives the node starting first a parallel of choosing branches that have chosen
    nothing yet, and the first branch that asks its child together with the child of
    every branch beside it, the way the statements of a parallel are grounded together.
    """

    children_of_the_other_branches: list[StatechartNode] = field(
        default_factory=lambda: [_node_succeeding_at_once("child of branch 1")]
    )
    """
    The child handed to each branch after the first, in their order.
    """

    failure_monitors_of_the_other_branches: list[list[StatechartNode]] = field(
        default_factory=lambda: [[]]
    )
    """
    The failure monitors of each of :attr:`children_of_the_other_branches`.
    """

    asked_nodes: list[str] = field(default_factory=list)
    """
    The name of every node that asked, once per question.
    """

    def choose_child(
        self, *, node: CompositeNodeChoosingItsChild
    ) -> StatechartNode | None:
        self.asked_nodes.append(node.name)
        if node.name == "starting first":
            branches = [
                CompositeNodeChoosingItsChild(name=f"branch {position}")
                for position in range(len(self.children_of_the_other_branches) + 1)
            ]
            return Sequence(nodes=[Parallel(nodes=branches)])
        if node.name != "branch 0":
            return super().choose_child(node=node)
        _, *other_branches = node.parent_node.nodes
        for branch, child, failure_monitors in zip(
            other_branches,
            self.children_of_the_other_branches,
            self.failure_monitors_of_the_other_branches,
        ):
            if branch.latest_child is None:
                branch.choose_child_with(
                    chooser=ChooserHandingOverOneChild(
                        child=child, failure_monitors=failure_monitors
                    )
                )
        return _node_succeeding_at_once("child of branch 0")


def test_a_branch_handed_its_child_by_another_choice_runs_it_unasked() -> None:
    chooser = ChooserGroundingTheBranchesTogether()
    exchange = ClientAndRunningStatechart(client_chooser=chooser)
    exchange.start()

    _run_reporting_the_waiting_nodes(exchange, ticks=10)

    handed = _running_node_named(exchange, "branch 1")
    assert [child.name for child in handed.chosen_children] == [
        child.name for child in chooser.children_of_the_other_branches
    ]
    assert handed.latest_child.life_cycle_state == LifeCycleValue.SUCCEEDED
    assert "branch 1" not in chooser.asked_nodes


def test_a_branch_handed_its_child_starts_it_with_the_child_of_the_branch_that_asked() -> (
    None
):
    exchange = ClientAndRunningStatechart(
        client_chooser=ChooserGroundingTheBranchesTogether()
    )
    exchange.start()

    _run_reporting_the_waiting_nodes(exchange, ticks=10)

    history = exchange.running.statechart.state_history
    start_ticks = {
        history.get_current_run_ticks_of_node(
            node=_running_node_named(exchange, f"branch {position}").latest_child
        ).start_tick
        for position in range(2)
    }
    assert len(start_ticks) == 1


def test_only_the_handed_branch_whose_child_failed_waits_for_a_new_one() -> None:
    chooser = ChooserGroundingTheBranchesTogether(
        children_of_the_other_branches=[
            NodeSucceedingOnObservingTrue(
                name="undecided", observation=ObservationStateValue.UNKNOWN
            )
        ],
        failure_monitors_of_the_other_branches=[[CountTicks(name="timeout", ticks=2)]],
    )
    exchange = ClientAndRunningStatechart(client_chooser=chooser)
    exchange.start()

    _run_reporting_the_waiting_nodes(exchange, ticks=15)

    handed = _running_node_named(exchange, "branch 1")
    undecided, chosen_again = handed.chosen_children
    assert chooser.asked_nodes.count("branch 1") == 1
    assert chooser.asked_nodes.count("branch 0") == 1
    assert undecided.life_cycle_state == LifeCycleValue.FAILED
    assert chosen_again.life_cycle_state == LifeCycleValue.SUCCEEDED
