"""
How Giskard tells whether the client of a goal is still there.
"""

from __future__ import annotations

from dataclasses import dataclass, field

from cramph.ros.statechart_presence import PeerAnnouncement, StatechartPresence
from giskardpy.middleware.ros2.exceptions import NoWatchedClientError
from krrood_synchronization.messages import Sender

# %% watching the client of a goal


@dataclass(kw_only=True)
class ClientWatchdog:
    """
    Announces the statechart of the running goal and reports when the client of that
    goal stopped announcing it.

    A goal outlives its client for as long as nobody notices, which leaves the robot
    executing a plan that nobody is waiting for anymore.
    """

    presence: StatechartPresence
    """
    Announces Giskard and hears the announcements of the clients.
    """

    watched_goal: PeerAnnouncement | None = field(init=False, default=None)
    """
    The client and the statechart of the running goal, or ``None`` while no goal runs.
    """

    @property
    def client(self) -> Sender:
        """
        The client of the running goal.

        :raises NoWatchedClientError: If no goal is being watched.
        """
        if self.watched_goal is None:
            raise NoWatchedClientError(check_type=type(self))
        return self.watched_goal.peer

    def watch(self, *, goal: PeerAnnouncement) -> None:
        """
        Announce the statechart of `goal` and watch its client from now on.

        A client that never announces the statechart is never reported gone, so an
        unknown client can never make Giskard stop a goal it is still waiting for.
        """
        self.watched_goal = goal
        self.presence.start_announcing(statechart_id=goal.statechart_id)

    def stop_watching(self) -> None:
        """
        Stop announcing and watching the goal that just ended.
        """
        if self.watched_goal is None:
            return
        self.presence.stop_announcing(statechart_id=self.watched_goal.statechart_id)
        self.watched_goal = None

    def is_client_gone(self) -> bool:
        """
        Whether the client of the running goal stopped announcing its statechart.
        """
        if self.watched_goal is None:
            return False
        return self.watched_goal.peer in self.presence.departed_peers(
            statechart_id=self.watched_goal.statechart_id
        )
