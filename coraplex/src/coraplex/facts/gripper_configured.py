"""
Whether a gripper stands in a configuration.
"""

from __future__ import annotations

from dataclasses import dataclass

from coraplex.facts.base import Fact
from cramph.context import StatechartContext
from giskardpy.motion_statechart.tasks.gripper import MoveGripper
from semantic_digital_twin.datastructures.robots.gripper_configuration import (
    GripperConfiguration,
)
from semantic_digital_twin.world_description.connections import ActiveConnection1DOF
from semantic_digital_twin.robots.robot_part_mixins import HasTwoFingers
from semantic_digital_twin.robots.robot_parts import EndEffector

# %% the fact


@dataclass(kw_only=True, eq=False)
class GripperConfigured(Fact):
    """
    Whether the gripper of :attr:`configuration` has reached it, as the motion that
    brings it there counts it: the fingertips of a two-finger gripper stand as far apart
    as the configuration says, the joints of any other hand are at its joint positions.

    Two of these are equal where their configurations ask the same end effector for the
    same joint positions, since a configuration equals only itself.
    """

    configuration: GripperConfiguration
    """
    The configuration the gripper is to stand in.
    """

    @property
    def _identity(
        self,
    ) -> tuple[EndEffector, tuple[ActiveConnection1DOF, ...], tuple[float, ...]]:
        """
        :return: What makes this fact the same statement as another: the end effector,
            and the joints and positions of the configuration.
        """
        return (
            self.configuration.end_effector,
            tuple(self.configuration.joint_state.connections),
            tuple(self.configuration.joint_state.target_values),
        )

    def __eq__(self, other: object) -> bool:
        """
        :return: Whether `other` is a fact of the same kind that asks the same joint
            positions of the same end effector.
        """
        return (
            isinstance(other, GripperConfigured) and self._identity == other._identity
        )

    def __hash__(self) -> int:
        """
        :return: The hash of what makes this fact equal to another.
        """
        return hash(self._identity)

    def is_true(self, *, context: StatechartContext) -> bool:
        end_effector = self.configuration.end_effector
        joint_state = self.configuration.joint_state
        if not isinstance(end_effector, HasTwoFingers):
            return joint_state.is_achieved()
        goal_separation = end_effector.separation_at(joint_state=joint_state)
        return (
            abs(end_effector.fingertips.separation - goal_separation)
            <= MoveGripper.threshold
        )
