"""
Choosing the children of the nodes of a running goal on the client.

A node of a goal may choose its child only once it runs, see
:class:`~cramph.composites.CompositeNodeChoosingItsChild`. The client holds what the
choice is made from, so it owns these nodes: Giskard leaves them waiting, the client
chooses on its copy of the statechart and publishes the change, which Giskard applies
before its next tick, see :class:`~cramph.statechart_stream.StatechartSynchronizer`.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from datetime import timedelta
from time import monotonic

from typing_extensions import Any

from cramph.data_types import Framework
from cramph.statechart_stream import StatechartSynchronizer
from giskardpy.middleware.ros2.exceptions import GiskardStatechartUpdateNotReceivedError
from giskardpy.middleware.ros2.feedback_publisher import MotionStatechartPayloadKey
from giskardpy.middleware.ros2.world_updates import (
    CatchingUpWithGiskard,
    ClientWorldUpdates,
)
from krrood.adapters.json_serializer import from_json
from krrood_synchronization.messages import StreamPosition


# %% a copy lagging behind Giskard


@dataclass(kw_only=True)
class StatechartLag:
    """
    How long the client's copy of the statechart of a goal has lagged behind the changes
    Giskard reports in the feedback of the goal.
    """

    timeout: timedelta
    """
    How long the copy may lag behind before the goal fails.
    """

    behind_since: float | None = field(default=None, init=False)
    """
    The :func:`time.monotonic` time of the first feedback the copy lagged behind since
    it last held what a feedback reported; ``None`` while it holds it.
    """

    def record_caught_up(self) -> None:
        """
        Record that the copy holds the changes the latest feedback reports.
        """
        self.behind_since = None

    def record_behind(self, *, position: StreamPosition) -> None:
        """
        Record that the copy lacks the changes the latest feedback reports.

        :param position: The position the feedback reports.
        :raises GiskardStatechartUpdateNotReceivedError: If the copy has lagged behind
            for :attr:`timeout`.
        """
        now = monotonic()
        if self.behind_since is None:
            self.behind_since = now
        if now - self.behind_since < self.timeout.total_seconds():
            return
        raise GiskardStatechartUpdateNotReceivedError(
            awaited_sequence_number=position.sequence_number, timeout=self.timeout
        )


# %% choosing on the client


@dataclass(kw_only=True)
class ChildChoiceClient:
    """
    Chooses the children of the nodes of a running goal that the client owns, on the
    client's copy of the statechart, once the copy and the client's world hold what the
    feedback of the goal reports.
    """

    statechart_synchronizer: StatechartSynchronizer
    """
    Keeps the client's copy in step with Giskard's and publishes the choices.
    """

    world_updates: ClientWorldUpdates
    """
    Tells whether the client's world contains the changes Giskard published while
    running the goal.
    """

    framework: Framework
    """
    The framework the client owns the nodes as, see
    :attr:`~cramph.node.CompositeNode.structure_owner`.
    """

    lag: StatechartLag
    """
    How long the copy has lagged behind what the feedback reports.
    """

    _catching_up: CatchingUpWithGiskard = field(init=False, repr=False)
    """
    Tells whether the client's world caught up with the changes the feedback reports.
    """

    def __post_init__(self) -> None:
        self._catching_up = CatchingUpWithGiskard(world_updates=self.world_updates)

    def answer(self, *, feedback: dict[str, Any]) -> None:
        """
        Let every node of :attr:`framework` waiting for a child choose one, and publish
        the choices, once the copy and the world hold the changes `feedback` reports. A
        node whose chooser has no choice yet is asked again with a later feedback.

        :raises DivergedFromPublisherError: If a change Giskard published could not be
            applied to the copy.
        :raises GiskardWorldUpdateNotReceivedError: If a change `feedback` reports does
            not reach the client's world within the timeout of :attr:`world_updates`
            while a node waits for a child.
        :raises GiskardStatechartUpdateNotReceivedError: If the copy has lagged behind
            the feedback for the timeout of :attr:`lag`.
        """
        if not self._holds_reported_changes(report=feedback):
            return
        statechart = self.statechart_synchronizer.statechart
        with self.statechart_synchronizer.holding_updates_back():
            if not statechart.nodes_waiting_for_a_child(structure_owner=self.framework):
                return
            if not self._catching_up.has_applied_the_changes_reported_in(
                report=feedback
            ):
                return
            statechart.choose_children_for_waiting_nodes(structure_owner=self.framework)
            self.statechart_synchronizer.publish_change_blocks()

    def _holds_reported_changes(self, *, report: dict[str, Any]) -> bool:
        """
        :param report: A feedback of the running goal.
        :return: Whether the copy holds the changes Giskard reports to have published to
            it.
        :raises DivergedFromPublisherError: If a change Giskard published could not be
            applied to the copy.
        :raises GiskardStatechartUpdateNotReceivedError: If the copy has lagged behind
            the feedback for the timeout of :attr:`lag`.
        """
        position_json = report.get(MotionStatechartPayloadKey.STATECHART_POSITION)
        if position_json is None:
            return True
        position = from_json(position_json)
        self.statechart_synchronizer.apply_ready_messages()
        divergence = self.statechart_synchronizer.divergence_from(
            publisher=position.origin
        )
        if divergence is not None:
            raise divergence
        if not self.statechart_synchronizer.has_caught_up_with(position=position):
            self.lag.record_behind(position=position)
            return False
        self.lag.record_caught_up()
        return True
