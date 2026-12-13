"""
Publishing the state of a running plan on a ROS topic, for dashboards outside the robot
such as a FIWARE context broker bridging the topic, see ``coraplex/docker/fiware``.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum, StrEnum

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.publisher import Publisher
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from typing_extensions import Self

from coraplex.exceptions import PlanStatePublishingWithoutRosNode
from coraplex.plans.executors import PlanExecutor, PlanProgress
from coraplex.robot_plans.actions.base import Action
from cramph.data_types import LifeCycleValue, ObservationStateValue
from cramph.executor import ExecutorExtension
from cramph.node import StatechartNode
from cramph.state_history import StateHistory, StateHistoryObserver
from giskardpy.motion_statechart.graph_node import Task

# %% publishing the plan state


class PlanStateKey(StrEnum):
    """
    The fixed names inside a published plan state.
    """

    PLAN = "plan"
    """
    The name of the status describing the plan as a whole.
    """

    OBSERVATION = "observation"
    """
    The key of the value holding what a node observes.
    """

    KIND = "kind"
    """
    The key of the value holding the node's :class:`NodeKind`.
    """

    PARENT = "parent"
    """
    The key of the value holding the unique name of the node holding the node, empty on
    the top layer.
    """

    ACTION = "action"
    """
    The key of the value holding the unique name of the action nearest above the node,
    the node itself if it is an action; empty if no action holds it.
    """

    DEPENDS_ON = "depends_on"
    """
    The key of the value holding the comma-separated unique names of the nodes the
    node's conditions read, leaving out the nodes it holds or is held by.
    """

    PARAMETERS = "parameters"
    """
    The key of the value holding an action's parameters as comma-separated
    ``name=value`` pairs; only actions carry it.
    """


class NodeKind(StrEnum):
    """
    What a node of a plan does, for a reader who wants to know what the robot is doing.
    """

    ACTION = "action"
    """
    A step of the plan a person would name, such as picking something up.
    """

    TASK = "task"
    """
    A motion the robot carries out for an action.
    """

    MONITOR = "monitor"
    """
    Any other node, watching or deciding how the plan goes on.
    """

    @classmethod
    def from_node(cls, *, node: StatechartNode) -> Self:
        """
        :param node: A node of a plan.
        :return: What `node` does.
        """
        if isinstance(node, Action):
            return cls.ACTION
        if isinstance(node, Task):
            return cls.TASK
        return cls.MONITOR


@dataclass(kw_only=True)
class PlanStatePublishing(ExecutorExtension, StateHistoryObserver):
    """
    Publishes the state of the plan a :class:`~coraplex.plans.executors.PlanExecutor`
    runs on :attr:`topic_name` whenever it changes, as a
    :class:`diagnostic_msgs.msg.DiagnosticArray`; see :meth:`plan_state`.

    The last state is kept for subscribers that join later.
    """

    topic_name: str = "/coraplex/plan_state"
    """
    The topic the plan state is published on.
    """

    executor: PlanExecutor | None = field(default=None, init=False, repr=False)
    """
    The executor whose plan is published, set once it compiled a plan.
    """

    publisher: Publisher | None = field(default=None, init=False, repr=False)
    """
    The publisher on :attr:`topic_name`, created once the first plan is compiled.
    """

    def after_compile(self, *, executor: PlanExecutor) -> None:
        """
        Start publishing the plan `executor` compiled.

        :raises PlanStatePublishingWithoutRosNode: If `executor` has no ROS node.
        """
        if executor.ros_node is None:
            raise PlanStatePublishingWithoutRosNode()
        if self.publisher is None:
            self.publisher = executor.ros_node.create_publisher(
                DiagnosticArray,
                self.topic_name,
                QoSProfile(
                    depth=1,
                    reliability=ReliabilityPolicy.RELIABLE,
                    durability=DurabilityPolicy.TRANSIENT_LOCAL,
                ),
            )
        self.executor = executor
        executor.statechart.state_history.add_observer(observer=self)

    def after_run(self, *, executor: PlanExecutor) -> None:
        # shortcut: a run stopped by an exception no node ended on stays published as
        # RUNNING; publish the PlanOutcome too once a dashboard needs that.
        executor.statechart.state_history.remove_observer(observer=self)

    def on_state_change(self, *, history: StateHistory) -> None:
        self.publisher.publish(self.plan_state())

    def plan_state(self) -> DiagnosticArray:
        """
        :return: The state of the plan :attr:`executor` compiled last: first a status
            named :attr:`PlanStateKey.PLAN` whose message is the
            :class:`~coraplex.plans.executors.PlanProgress`, then one status per node of
            the statechart, named by its unique name, whose message is its life cycle
            state.
        """
        progress = self.executor.plan_progress
        plan_status = DiagnosticStatus(
            level=(
                DiagnosticStatus.ERROR
                if progress == PlanProgress.FAILED
                else DiagnosticStatus.OK
            ),
            name=PlanStateKey.PLAN,
            message=progress,
        )
        message = DiagnosticArray(
            status=[
                plan_status,
                *(
                    self._node_status(node=node)
                    for node in self.executor.statechart.nodes
                ),
            ]
        )
        message.header.stamp = self.executor.ros_node.get_clock().now().to_msg()
        return message

    def _node_status(self, *, node: StatechartNode) -> DiagnosticStatus:
        """
        :param node: A node of the published plan's statechart.
        :return: The status of `node`: an error once it failed or was interrupted, a
            warning while it is paused; its values are :meth:`_node_details`.
        """
        life_cycle_state = node.life_cycle_state
        return DiagnosticStatus(
            level={
                LifeCycleValue.FAILED: DiagnosticStatus.ERROR,
                LifeCycleValue.INTERRUPTED: DiagnosticStatus.ERROR,
                LifeCycleValue.PAUSED: DiagnosticStatus.WARN,
            }.get(life_cycle_state, DiagnosticStatus.OK),
            name=node.unique_name,
            message=life_cycle_state.name,
            values=[
                KeyValue(key=key, value=value)
                for key, value in self._node_details(node=node).items()
            ],
        )

    @staticmethod
    def _node_details(*, node: StatechartNode) -> dict[PlanStateKey, str]:
        """
        :param node: A node of the published plan's statechart.
        :return: What `node` observes and where it stands in the plan, by the keys
            :class:`PlanStateKey` documents.
        """
        parent = node.parent_node
        action = Action.enclosing_action_of(node=node)
        read_nodes = {
            read_node.unique_name
            for condition in node.conditions
            for read_node in condition.node_dependencies
            if not node.is_ancestor_or_descendant_of(other=read_node)
        }
        details = {
            PlanStateKey.OBSERVATION: ObservationStateValue(
                node.observation_state
            ).name,
            PlanStateKey.KIND: NodeKind.from_node(node=node),
            PlanStateKey.PARENT: "" if parent is None else parent.unique_name,
            PlanStateKey.ACTION: "" if action is None else action.unique_name,
            PlanStateKey.DEPENDS_ON: ",".join(sorted(read_nodes)),
        }
        if isinstance(node, Action):
            # shortcut: a parameter that is no enum shows as its str(), which can be long
            # for world entities; give them a short label once a dashboard shows them.
            details[PlanStateKey.PARAMETERS] = ", ".join(
                f"{name}={value.name if isinstance(value, Enum) else value}"
                for name, value in node.designator_parameter.items()
            )
        return details
