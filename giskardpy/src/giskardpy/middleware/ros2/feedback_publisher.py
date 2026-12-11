"""
The feedback Giskard sends the action client about how far the running goal published
its changes.
"""

from __future__ import annotations

import json
from dataclasses import dataclass, field
from enum import StrEnum

from json_msgs.action import JsonAction
from typing_extensions import TYPE_CHECKING, Any

from cramph.executor import StatechartExecutor
from cramph.statechart_stream import TickedStatechartSynchronizer
from giskardpy.middleware.ros2.action_server import ActionServerHandler
from krrood.adapters.json_serializer import to_json

if TYPE_CHECKING:
    from giskardpy.middleware.ros2.world_updates import OutgoingWorldUpdates


class MotionStatechartPayloadKey(StrEnum):
    """
    The keys of the feedback and the result of a goal sent to the action client.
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
    the client's copy has to contain before the client reads its states; left out while
    it published nothing.
    """


@dataclass(kw_only=True)
class ActionFeedbackPublisher:
    """
    Tells the action client how far the changes of the running goal to Giskard's world
    and to its motion statechart were published; the client follows both on their
    topics.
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

    statechart_synchronizer: TickedStatechartSynchronizer
    """
    Publishes the changes of the motion statechart of the goal.
    """

    last_history_length: int = field(init=False, default=-1)
    """
    Length of the statechart history at the most recent feedback, used to detect state
    changes.
    """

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
        Send feedback regardless of whether anything changed, while an action goal
        runs.
        """
        if self.executor.statechart is None or not self.action_server.is_running_goal():
            return
        self.send(data=self.create_published_positions())

    def create_published_positions(self) -> dict[str, Any]:
        """
        Collect how far the changes of the goal's world and statechart were published.
        """
        positions = {}
        published_position = self.outgoing_world_updates.published_position_of_goal()
        if published_position is not None:
            positions[MotionStatechartPayloadKey.PUBLISHED_POSITION] = to_json(
                published_position
            )
        if self.statechart_synchronizer.published_sequence_number > 0:
            positions[MotionStatechartPayloadKey.STATECHART_POSITION] = to_json(
                self.statechart_synchronizer.latest_published_position
            )
        return positions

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
