"""
The feedback Giskard sends the action client about the motion statechart of the
running goal.
"""

from __future__ import annotations

from cramph.reported_statechart import NodeStatesPublisher, StatechartPayloadKey
import json
from dataclasses import dataclass, field
from enum import StrEnum

from json_msgs.action import JsonAction
from typing_extensions import TYPE_CHECKING, Any

from cramph.executor import StatechartExecutor
from cramph.statechart_stream import StatechartSynchronizer
from giskardpy.middleware.ros2.action_server import ActionServerHandler
from krrood.adapters.json_serializer import to_json

if TYPE_CHECKING:
    from giskardpy.middleware.ros2.world_updates import OutgoingWorldUpdates


class MotionStatechartPayloadKey(StrEnum):
    """
    The keys of the motion statechart feedback sent to the action client on top of the
    :class:`~cramph.reported_statechart.StatechartPayloadKey`.
    """

    PUBLISHED_POSITION = "published_position"
    """
    The position Giskard's world published its changes up to while the goal ran, which
    the client's world has to contain before the client reads it; left out if the goal
    published nothing.
    """

    STATECHART_POSITION = "statechart_position"
    """
    The position the motion statechart of the goal published its changes up to, which
    the client's copy has to contain before the client reads its states or answers a
    node waiting for a child; left out while it published nothing.
    """


@dataclass(kw_only=True)
class ActionFeedbackPublisher:
    """
    Reports the state of the running motion statechart to the action client.
    """

    executor: StatechartExecutor
    """
    The executor holding the motion statechart that is reported on.
    """

    action_server: ActionServerHandler
    """
    The action server the feedback is sent through.
    """

    outgoing_world_updates: OutgoingWorldUpdates
    """
    Tells which changes of Giskard's world the running goal published.
    """

    node_states_publisher: NodeStatesPublisher
    """
    Numbers the node states of every feedback and result, so that a reader of the
    feedback takes over none older than one it took over.
    """

    statechart_synchronizer: StatechartSynchronizer
    """
    Publishes the changes of the motion statechart of the goal to the client.
    """

    last_history_length: int = field(init=False, default=-1)
    """
    Length of the statechart history at the most recent feedback, used to detect state
    changes.
    """

    sent_change_block_count: int = field(init=False, default=0)
    """
    How many change blocks of the statechart the feedback covered so far, by sending
    either the structure or the blocks themselves.
    """

    def publish_structure(self) -> None:
        """
        Send the state of the motion statechart together with its structure.

        Serializing the structure is expensive, so it is sent once while the goal is
        compiled instead of from inside a control cycle.
        """
        if self.executor.statechart is None:
            return
        data = self.create_states()
        data[StatechartPayloadKey.STATECHART] = (
            self.executor.statechart.create_structure_copy().to_json()
        )
        data[StatechartPayloadKey.GOAL_ID] = self.action_server.goal_id
        self.last_history_length = len(self.executor.statechart.state_history)
        self.sent_change_block_count = len(
            self.executor.statechart.structure_change_recorder.change_blocks
        )
        self.send(data=data)

    def publish_if_changed(self) -> None:
        """
        Send feedback when the state of the motion statechart changed.
        """
        if self.executor.statechart is None:
            return
        if not self.has_state_changed():
            return
        self.publish()

    def publish(self) -> None:
        """
        Send feedback regardless of whether anything changed, with the change blocks the
        statechart closed since the structure or the change blocks were sent last.
        """
        statechart = self.executor.statechart
        if statechart is None:
            return
        data = self.create_states()
        data[StatechartPayloadKey.GOAL_ID] = self.action_server.goal_id
        unsent_change_blocks = statechart.structure_change_recorder.change_blocks[
            self.sent_change_block_count :
        ]
        if unsent_change_blocks:
            data[StatechartPayloadKey.CHANGE_BLOCKS] = [
                change_block.create_structure_copy().to_json()
                for change_block in unsent_change_blocks
            ]
            self.sent_change_block_count = len(
                statechart.structure_change_recorder.change_blocks
            )
        self.send(data=data)

    def create_states(self) -> dict[str, Any]:
        """
        Collect the states of the nodes of the motion statechart, and how far the
        changes of the goal's world and statechart were published.
        """
        motion_statechart = self.executor.statechart
        states = {
            StatechartPayloadKey.NODE_STATES: to_json(
                self.node_states_publisher.report(
                    statechart=motion_statechart, tick_count=self.executor.tick_count
                )
            ),
        }
        published_position = self.outgoing_world_updates.published_position_of_goal()
        if published_position is not None:
            states[MotionStatechartPayloadKey.PUBLISHED_POSITION] = to_json(
                published_position
            )
        if self.statechart_synchronizer.published_sequence_number > 0:
            states[MotionStatechartPayloadKey.STATECHART_POSITION] = to_json(
                self.statechart_synchronizer.latest_published_position
            )
        return states

    def has_state_changed(self) -> bool:
        """
        Whether the statechart history grew since the last feedback.
        """
        history_length = len(self.executor.statechart.state_history)
        has_changed = self.last_history_length != history_length
        if has_changed:
            self.last_history_length = history_length
        return has_changed

    def send(self, *, data: dict[str, Any]) -> None:
        """
        Publish the given data as action feedback.
        """
        message = JsonAction.Feedback()
        message.feedback = json.dumps(data)
        self.action_server.send_feedback(message=message)
