"""
Executors that run a statechart together with a remote Giskard over ROS.
"""

from __future__ import annotations

import json
from abc import ABC, abstractmethod
from asyncio import get_event_loop
from dataclasses import dataclass, field
from datetime import timedelta
from time import monotonic, sleep

from json_msgs.action import JsonAction
from json_msgs.action._json_action import JsonAction_Result
from cramph.context import ContextExtension, StatechartContext
from cramph.data_types import Framework
from cramph.executor import (
    Executor,
    ExecutorExtension,
    Pacer,
    RealTimePacer,
    StatechartExecutor,
)
from cramph.ros.statechart_fetching import StatechartFetchServer
from cramph.ros.statechart_presence import StatechartPresence
from cramph.ros.statechart_topic import (
    StatechartSynchronizerOnTopic,
    StatechartTopic,
    TickedStatechartSynchronizerOnTopic,
)
from cramph.statechart import Statechart
from semantic_digital_twin.adapters.ros import background_node
from giskardpy.middleware.ros2.exceptions import (
    GiskardDidNotTakeOverStatechartError,
    GiskardStatechartUpdateNotReceivedError,
    NoActiveGoalToCancelError,
    PeerContextWithoutFrameworkError,
    PeerLeftStatechartError,
    StatechartNotEndedByResultError,
)
from giskardpy.middleware.ros2.feedback_publisher import MotionStatechartPayloadKey
from giskardpy.middleware.ros2.motion_goal import DebugOutput, MotionGoal
from giskardpy.middleware.ros2.action_client import GiskardActionClient
from giskardpy.middleware.ros2.world_updates import ClientWorldUpdates
from giskardpy.motion_control import MotionControl
from rclpy import Context, Parameter, Future
from action_msgs.msg import GoalStatus
from rclpy.node import Node
from krrood.adapters.json_serializer import from_json
from krrood_synchronization.messages import Sender, StreamPosition
from semantic_digital_twin.adapters.ros.world_fetcher import join_shared_world
from semantic_digital_twin.adapters.ros.world_synchronizer import WorldSynchronizer
from semantic_digital_twin.adapters.world_entity_kwargs_tracker import (
    WorldEntityWithIDKwargsTracker,
)
from semantic_digital_twin.datastructures.prefixed_name import PrefixedName
from semantic_digital_twin.robots.robot_parts import AbstractRobot
from semantic_digital_twin.world import World


# %% handing a statechart over to Giskard


@dataclass(kw_only=True)
class RemoteGiskardExecutor(Executor, ABC):
    """
    Executes a statechart together with a Giskard reached over ROS: hands it over as a
    goal, keeps it in step with the changes Giskard publishes while it runs, see
    :attr:`statechart_synchronizer`, and takes over the result.

    The statechart is built in :attr:`context`, whose world is kept in step with the
    world of Giskard.

    :param node_handle: node used to talk to Giskard
    :param giskard_node_name: node name of Giskard
    :param world: world to keep in step with the world of Giskard, fetched from Giskard
        when neither it nor :attr:`context` is given
    """

    context: StatechartContext | None = field(default=None, kw_only=True)
    """
    The context the statecharts sent to Giskard are built in.

    When not given, it is built over :attr:`world` with what
    :class:`~giskardpy.motion_control.MotionControl` adds to a context, which the motion
    nodes need to expand.
    """

    node_handle: Node
    giskard_node_name: str = "giskard"
    world: World = None
    _client: GiskardActionClient = None

    world_updates: ClientWorldUpdates = field(init=False, default=None)
    """
    Keeps this world in step with the world Giskard controls around a goal.
    """

    statechart_update_timeout: timedelta = field(
        default=timedelta(seconds=30), kw_only=True
    )
    """
    How long to wait for Giskard's copy of a statechart handed over to publish its first
    update, and, once a goal ended, for the changes Giskard published to reach the
    compiled statechart.
    """

    statechart_topic: StatechartTopic | None = field(init=False, default=None)
    """
    The connection the changes Giskard publishes to the statecharts arrive through.
    """

    statechart_synchronizer: StatechartSynchronizerOnTopic | None = field(
        init=False, default=None
    )
    """
    Applies the changes Giskard publishes to the compiled statechart while it runs.
    """

    presence: StatechartPresence | None = field(init=False, default=None)
    """
    Announces the statechart this client runs to its other peers, Giskard among them, or
    ``None`` while this client does not announce itself.
    """

    def __post_init__(self):
        """
        Take the world of :attr:`context`, or else join the world Giskard serves, and
        connect to the command action of Giskard.
        """
        super().__post_init__()
        if self.context is not None:
            self.world = self.context.world
        if self.world is None:
            self.node_handle.get_logger().info(
                "No world provided, fetching from service"
            )
            self.world = join_shared_world(self.node_handle, timeout_seconds=300)
            self.node_handle.get_logger().info("world synced")
        if self.context is None:
            self.context = StatechartContext(world=self.world)
            MotionControl().extend_context(context=self.context)
        self.world_updates = ClientWorldUpdates(
            world_synchronizer=WorldSynchronizer.from_world(world=self.world)
        )
        self.statechart_topic = StatechartTopic(node=self.node_handle)
        self.statechart_synchronizer = self._create_statechart_synchronizer()
        giskard_topic = f"{self.giskard_node_name}/command"
        self._client = GiskardActionClient(
            node_handle=self.node_handle,
            action_type=JsonAction,
            action_name=giskard_topic,
        )
        sleep(0.3)

    @abstractmethod
    def _create_statechart_synchronizer(self) -> StatechartSynchronizerOnTopic:
        """
        :return: The synchronizer keeping the compiled statechart in step with Giskard's
            copy over :attr:`statechart_topic`.
        """

    def default_context_extensions(self) -> list[ContextExtension]:
        return []

    def default_executor_extensions(self) -> list[ExecutorExtension]:
        return []

    @property
    def client(self) -> Sender:
        """
        Who this client is, as it names itself in its goals and its announcements.
        """
        return self.world_updates.world_synchronizer.origin.sender

    def announce_presence(self) -> None:
        """
        Announce from now on, while a statechart runs, that this client runs it.

        Giskard stops the goal of a client whose announcements stop arriving, and never
        that of a client that does not announce itself.

        Does nothing if this client already announces itself.
        """
        if self.presence is not None:
            return
        self.presence = StatechartPresence(node=self.node_handle, peer=self.client)

    def start_announcing_the_statechart(self) -> None:
        """
        Announce that this client runs :attr:`statechart`, if it announces itself at
        all, see :meth:`announce_presence`.
        """
        if self.presence is None:
            return
        self.presence.start_announcing(statechart_id=self.statechart.statechart_id)

    def stop_announcing_the_statechart(self) -> None:
        """
        Stop announcing that this client runs :attr:`statechart`.
        """
        if self.presence is None:
            return
        self.presence.stop_announcing(statechart_id=self.statechart.statechart_id)

    @property
    def robot_name(self) -> PrefixedName:
        return self.robot.name

    @property
    def robot(self) -> AbstractRobot:
        """
        :return: The first robot in the world.
        """
        return self.world.get_semantic_annotations_by_type(
            semantic_annotation_type=AbstractRobot
        )[0]

    def _wait_for_statechart_update(self, *, position: StreamPosition | None) -> bool:
        """
        Wait until the compiled statechart holds the change Giskard published at
        `position`, see :attr:`statechart_update_timeout`.

        :return: Whether it caught up, which it has if there is no `position`.
        """
        return position is None or self.statechart_synchronizer.wait_for_update(
            position=position, timeout=self.statechart_update_timeout
        )

    def _catch_up_with_result(self, *, result: JsonAction_Result) -> None:
        """
        Wait until the final changes of a finished goal reached the world and the
        compiled statechart. For an aborted goal, a statechart that compiled catches up
        as far as it can before the reason for the abort is raised.

        :param result: result of a goal that succeeded or was aborted
        :raises Exception: The exception that made Giskard abort the goal, see
            :meth:`GiskardActionClient.create_abort_exception`, caused by the error the
            feedback callback raised, if it raised one.
        :raises DivergedFromPublisherError: If a change Giskard published to the
            statechart of a goal that succeeded could not be applied to it.
        :raises GiskardStatechartUpdateNotReceivedError: If the statechart of a goal
            that succeeded does not catch up within :attr:`statechart_update_timeout`.
        """
        result_json = json.loads(result.result.result)
        position_json = result_json.get(MotionStatechartPayloadKey.STATECHART_POSITION)
        position = None if position_json is None else from_json(position_json)
        if result.status == GoalStatus.STATUS_ABORTED:
            self._wait_for_statechart_update(position=position)
            raise self._client.create_abort_exception(
                result=result,
                **WorldEntityWithIDKwargsTracker.from_world(
                    world=self.world
                ).create_kwargs(),
            ) from self._client.feedback_error
        self.world_updates.wait_for_the_changes_of_a_goal(result=result_json)
        if not self._wait_for_statechart_update(position=position):
            divergence = self.statechart_synchronizer.divergence_from(
                publisher=position.origin
            )
            if divergence is not None:
                raise divergence
            raise GiskardStatechartUpdateNotReceivedError(
                awaited_sequence_number=position.sequence_number,
                timeout=self.statechart_update_timeout,
            )

    def _check_statechart_ended(self) -> None:
        """
        :raises StatechartNotEndedByResultError: If a goal that succeeded leaves the
            statechart not ended.
        """
        if not self.statechart.is_ended():
            raise StatechartNotEndedByResultError()

    def _create_goal_message(
        self,
        *,
        debug_output: DebugOutput,
        statechart_position: StreamPosition | None = None,
    ) -> JsonAction.Goal:
        """
        Wrap the compiled statechart into a goal that names the change of this world it
        was built on.

        :param debug_output: what Giskard produces to debug the goal
        :param statechart_position: see :attr:`MotionGoal.statechart_position`
        :return: action goal message holding the serialized motion goal
        """
        goal_msg = JsonAction.Goal()
        goal = MotionGoal.from_motion_statechart(
            motion_statechart=self.statechart,
            client=self.client,
            required_position=self.world_updates.required_position(),
            debug_output=debug_output,
            statechart_position=statechart_position,
        )
        goal_msg.goal = json.dumps(goal.to_json())
        return goal_msg

    def cancel_goal_async(self) -> Future:
        """
        Stops the goal that was last sent to Giskard.

        :return: future that completes once the cancel request was answered
        """
        try:
            future = self._client._goal_handle.cancel_goal_async()
        except AttributeError as e:
            raise NoActiveGoalToCancelError()
        return future

    def close(self) -> None:
        """
        Withdraw the action client and the statechart topic connection from the ROS
        graph and stop announcing this client, if it announces itself.

        :attr:`node_handle` is left untouched, since its caller owns it.
        """
        self._client.close()
        self.statechart_topic.close()
        if self.presence is None:
            return
        self.presence.stop()


# %% Giskard ticking every node


@dataclass(kw_only=True)
class GiskardClientExecutor(RemoteGiskardExecutor):
    """
    Executes a statechart by sending it to Giskard over ROS, which ticks every node of
    it, and waiting until it ended there; the compiled statechart follows Giskard's.
    """

    announces_presence: bool = field(default=False, kw_only=True)
    """
    Whether this client announces itself from the start, see
    :meth:`~RemoteGiskardExecutor.announce_presence`.

    .. note:: Off by default: a client on a machine too busy to announce itself in time
        looks just like one that died, and this client ticks no node.
    """

    def __post_init__(self) -> None:
        """
        Also announces this client if :attr:`announces_presence`, see
        :meth:`RemoteGiskardExecutor.__post_init__`.
        """
        super().__post_init__()
        if self.announces_presence:
            self.announce_presence()

    @property
    def ticking_framework(self) -> Framework:
        """
        :return: Giskard, which ticks the statecharts this client sends, see
            :attr:`~cramph.executor.Executor.ticking_framework`.
        """
        return Framework.GISKARDPY

    def _create_statechart_synchronizer(self) -> StatechartSynchronizerOnTopic:
        return StatechartSynchronizerOnTopic(
            sender=self.client,
            topic=self.statechart_topic,
            required_participants=[self.world_updates.world_synchronizer],
        )

    def compile(self, *, statechart: Statechart) -> None:
        """
        Does what :meth:`Executor.compile` does, follows the changes Giskard will
        publish to `statechart`, then tells every extension that it is compiled.
        """
        super().compile(statechart=statechart)
        self.statechart_synchronizer.start_synchronizing(statechart=statechart)
        self._notify_compiled()

    def execute_async(self, *, debug_output: DebugOutput = DebugOutput()) -> Future:
        """
        Sends the compiled statechart to Giskard without waiting for it to end, see
        :meth:`get_result`.

        :param debug_output: what Giskard produces to debug this goal
        :return: future that completes once Giskard accepted or rejected the goal
        """
        self.statechart.sanity_check()
        self.start_announcing_the_statechart()
        return self._client.send_goal_async(
            goal=self._create_goal_message(debug_output=debug_output)
        )

    def execute(self, *, debug_output: DebugOutput = DebugOutput()) -> None:
        """
        Sends the compiled statechart to Giskard, keeps it in step with the changes
        Giskard publishes while it runs, waits until it ended there and its final
        changes arrived, and tells every extension that the run stopped.

        A goal that fails raises the exception that made Giskard abort it, for example
        :class:`WorldModelModifiedDuringMotionError` when another process modified the
        world model while the motion was running.

        :param debug_output: what Giskard produces to debug this goal
        :raises StatechartNotEndedByResultError: If a goal that succeeded leaves the
            statechart not ended.
        """
        self.statechart.sanity_check()
        goal_message = self._create_goal_message(debug_output=debug_output)
        self.start_announcing_the_statechart()
        try:
            self._catch_up_with_result(result=self._client.send_goal(goal=goal_message))
            self._check_statechart_ended()
        finally:
            self.stop_announcing_the_statechart()
            self.finish_run()

    async def get_result(self):
        """
        Wait for the goal sent with :func:`execute_async` and its final changes, and
        tell every extension that the run stopped.

        A goal that fails raises the exception that made Giskard abort it, for example
        :class:`WorldModelModifiedDuringMotionError` when another process modified the
        world model while the motion was running.
        """
        try:
            result = await self._client.get_result()
            self._catch_up_with_result(result=result)
            self._check_statechart_ended()
        finally:
            self.stop_announcing_the_statechart()
            self.finish_run()


# %% Giskard and the client ticking their own nodes


@dataclass(kw_only=True)
class GiskardPeerExecutor(RemoteGiskardExecutor, StatechartExecutor):
    """
    Executes a statechart together with Giskard over ROS, each ticking its own nodes:

    this client ticks the nodes of the framework of :attr:`context`, Giskard the motion
    nodes, and each applies the changes of the other before its next tick, see
    :class:`~cramph.statechart_stream.TickedStatechartSynchronizer`.
    """

    pacer: Pacer = field(default_factory=RealTimePacer, kw_only=True)
    """
    Paces the ticks of the nodes of this client.
    """

    statechart_fetch_server: StatechartFetchServer | None = field(
        init=False, default=None
    )
    """
    Serves the snapshot of the running statechart to the processes that join it, such as
    an inspector.
    """

    def __post_init__(self) -> None:
        """
        Also announces this client, since the nodes it ticks stop changing once it is
        gone, and serves the snapshot of the statechart it runs, see
        :meth:`RemoteGiskardExecutor.__post_init__`.

        :raises PeerContextWithoutFrameworkError: If :attr:`context` names no framework.
        """
        if self.context is None or self.context.framework is None:
            raise PeerContextWithoutFrameworkError()
        super().__post_init__()
        self.announce_presence()
        self.statechart_fetch_server = StatechartFetchServer(
            node=self.node_handle, synchronizer=self.statechart_synchronizer
        )

    def _create_statechart_synchronizer(self) -> TickedStatechartSynchronizerOnTopic:
        """
        Also ticks with this executor, as one of its :attr:`extensions`.
        """
        synchronizer = TickedStatechartSynchronizerOnTopic(
            sender=self.client,
            topic=self.statechart_topic,
            required_participants=[self.world_updates.world_synchronizer],
        )
        self.extensions.append(synchronizer)
        return synchronizer

    def execute(self, *, debug_output: DebugOutput = DebugOutput()) -> None:
        """
        Hands the compiled statechart over to Giskard and ticks the nodes of this client
        until Giskard's result arrived, then takes the result over as
        :meth:`GiskardClientExecutor.execute` does. A run that ends before the result
        cancels the goal.

        :param debug_output: what Giskard produces to debug this goal
        :raises GiskardDidNotTakeOverStatechartError: If Giskard publishes no update of
            the statechart within :attr:`statechart_update_timeout`.
        :raises PeerLeftStatechartError: If a peer that announced that it runs the
            statechart stopped announcing it.
        :raises StatechartNotEndedByResultError: If a goal that succeeded leaves the
            statechart not ended once this client ticked after Giskard's final changes.
        """
        self.statechart.sanity_check()
        goal_message = self._create_goal_message(
            debug_output=debug_output,
            statechart_position=self.statechart_synchronizer.mark_handed_over(),
        )
        self.start_announcing_the_statechart()
        try:
            self._client.start_goal(goal=goal_message)
            self._wait_until_giskard_took_over()
            while self._client.result is None:
                self._raise_if_a_peer_left()
                self.tick()
                self.pacer.sleep()
            self._catch_up_with_result(
                result=get_event_loop().run_until_complete(self._client.get_result())
            )
            self.tick()
            self._check_statechart_ended()
        finally:
            self.stop_announcing_the_statechart()
            self._client.cancel_running_goal()
            self.finish_run()

    def close(self) -> None:
        """
        Also stops serving the snapshot of the statechart, see
        :meth:`RemoteGiskardExecutor.close`.
        """
        self.statechart_fetch_server.close()
        super().close()

    def _raise_if_a_peer_left(self) -> None:
        """
        :raises PeerLeftStatechartError: If a peer that announced that it runs
            :attr:`statechart` stopped announcing it.
        """
        departed_peers = self.presence.departed_peers(
            statechart_id=self.statechart.statechart_id
        )
        if departed_peers:
            raise PeerLeftStatechartError(
                statechart_id=self.statechart.statechart_id, peers=departed_peers
            )

    def _wait_until_giskard_took_over(self) -> None:
        """
        Wait until an update of Giskard's copy of the statechart arrived, so that the
        updates of this client reach it, or until the result of the goal arrived.

        :raises GiskardDidNotTakeOverStatechartError: If neither arrives within
            :attr:`statechart_update_timeout`.
        """
        deadline = monotonic() + self.statechart_update_timeout.total_seconds()
        while not self.statechart_synchronizer.has_heard_from_another_copy():
            if self._client.result is not None:
                return
            if monotonic() >= deadline:
                raise GiskardDidNotTakeOverStatechartError(
                    timeout=self.statechart_update_timeout
                )
            sleep(self.statechart_synchronizer.update_poll_interval.total_seconds())


@dataclass(kw_only=True)
class GiskardClientExecutorNode(GiskardClientExecutor):
    """
    A :class:`GiskardClientExecutor` that creates and owns its own ros node.
    """

    node_name: str = "giskard_client"
    """
    The name of the ros node this executor creates.
    """

    giskard_node_name: str = "giskard"
    """
    The name of the ros node of the Giskard this executor talks to.
    """

    ros_context: Context | None = field(kw_only=True, default=None)
    """
    The ros context the node is created in, or None for the default context.
    """

    cli_args: list[str] | None = field(kw_only=True, default=None)
    """
    Command line arguments of the node.
    """

    namespace: str | None = field(kw_only=True, default=None)
    """
    The namespace of the node.
    """

    use_global_arguments: bool = field(kw_only=True, default=True)
    """
    Whether the node uses the global command line arguments.
    """

    enable_rosout: bool = field(kw_only=True, default=True)
    """
    Whether the node logs to rosout.
    """

    start_parameter_services: bool = field(kw_only=True, default=True)
    """
    Whether the node offers its parameter services.
    """

    parameter_overrides: list[Parameter] | None = field(kw_only=True, default=None)
    """
    Parameters that override the declared defaults of the node.
    """

    allow_undeclared_parameters: bool = field(kw_only=True, default=False)
    """
    Whether the node accepts parameters it did not declare.
    """

    automatically_declare_parameters_from_overrides: bool = field(
        kw_only=True, default=False
    )
    """
    Whether the node declares every parameter of :attr:`parameter_overrides`.
    """

    enable_logger_service: bool = field(kw_only=True, default=False)
    """
    Whether the node offers the services to get and set its logger levels.
    """

    node_handle: Node = field(init=False)
    """
    The ros node this executor created.
    """

    def __post_init__(self):
        self.node_handle = Node(
            self.node_name,
            context=self.ros_context,
            cli_args=self.cli_args,
            namespace=self.namespace,
            use_global_arguments=self.use_global_arguments,
            enable_rosout=self.enable_rosout,
            start_parameter_services=self.start_parameter_services,
            parameter_overrides=self.parameter_overrides,
            allow_undeclared_parameters=self.allow_undeclared_parameters,
            automatically_declare_parameters_from_overrides=self.automatically_declare_parameters_from_overrides,
            enable_logger_service=self.enable_logger_service,
        )
        background_node.executor.add_node(self.node_handle)
        super().__post_init__()

    def close(self) -> None:
        """
        Stop the heartbeat and destroy the node this executor created for itself.

        Removes the node from Giskard's shared executor before destroying it, since a
        destroyed node left registered there would break the next spin.
        """
        super().close()
        background_node.executor.remove_node(self.node_handle)
        self.node_handle.destroy_node()
