"""
Whether parts of the robot stand in a posture its description declares, such as a raised
torso or parked arms.
"""

from __future__ import annotations

from dataclasses import dataclass

from coraplex.facts.base import RobotStateFact
from coraplex.plans.context_extensions import RobotAccess
from cramph.context import StatechartContext
from semantic_digital_twin.datastructures.definitions import (
    StaticJointState,
    TorsoState,
)
from semantic_digital_twin.robots.robot_parts import Arm

# %% the torso


@dataclass(kw_only=True, unsafe_hash=True)
class TorsoAt(RobotStateFact):
    """
    Whether the torso of the robot of the context is in :attr:`torso_state`.
    """

    torso_state: TorsoState
    """
    The posture of the torso that its description declares.
    """

    def is_true(self, *, context: StatechartContext) -> bool:
        robot = context.require_extension(extension_type=RobotAccess).robot
        return (
            robot.get_torso()
            .get_joint_state_by_type(state_type=self.torso_state)
            .is_achieved()
        )


# %% the arms


@dataclass(kw_only=True, unsafe_hash=True)
class ArmsParked(RobotStateFact):
    """
    Whether every one of :attr:`arms` is in its park position.
    """

    arms: tuple[Arm, ...]
    """
    The arms that are parked.
    """

    def is_true(self, *, context: StatechartContext) -> bool:
        return all(
            arm.get_joint_state_by_type(state_type=StaticJointState.PARK).is_achieved()
            for arm in self.arms
        )


@dataclass(kw_only=True, unsafe_hash=True)
class AllArmsParked(RobotStateFact):
    """
    Whether every arm of the robot of the context is in its park position.
    """

    def is_true(self, *, context: StatechartContext) -> bool:
        robot = context.require_extension(extension_type=RobotAccess).robot
        return all(
            arm.get_joint_state_by_type(state_type=StaticJointState.PARK).is_achieved()
            for arm in robot.all_arms
        )
