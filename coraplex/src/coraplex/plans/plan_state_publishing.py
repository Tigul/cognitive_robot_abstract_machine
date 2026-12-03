"""
Publishing the state of a running plan on a ROS topic, for dashboards outside the robot
such as a FIWARE context broker bridging the topic, see ``coraplex/docker/fiware``.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import StrEnum

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.publisher import Publisher
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from coraplex.exceptions import PlanStatePublishingWithoutRosNode
from coraplex.plans.executors import PlanExecutor, PlanProgress
from cramph.data_types import LifeCycleValue, ObservationStateValue
from cramph.executor import ExecutorExtension
from cramph.node import StatechartNode
from cramph.state_history import StateHistory, StateHistoryObserver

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

    @staticmethod
    def _node_status(*, node: StatechartNode) -> DiagnosticStatus:
        """
        :param node: A node of the published plan's statechart.
        :return: The status of `node`: an error once it failed or was interrupted, a
            warning while it is paused.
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
                KeyValue(
                    key=PlanStateKey.OBSERVATION,
                    value=ObservationStateValue(node.observation_state).name,
                )
            ],
        )
