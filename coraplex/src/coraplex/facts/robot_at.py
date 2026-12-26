"""
Whether a robot's base stands at a pose on the floor, or faces a target.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

import krrood.symbolic_math.symbolic_math as sm
from coraplex.facts.base import RobotStateFact
from coraplex.plans.context_extensions import RobotAccess
from cramph.context import StatechartContext
from krrood_spatial_math.cartesian_frame_3_dimensional import CartesianFrame3Dimensional
from krrood_spatial_math.spatial_types import Pose3Dimensional
from krrood_spatial_math.spatial_types_2_dimensional import Pose2Dimensional

# %% facts about the pose of the base


@dataclass(kw_only=True, eq=False)
class RobotAt(RobotStateFact):
    """
    Whether the base of the robot of the context has arrived at :attr:`base_pose`,
    facing the way the pose's heading gives, as a drive to that pose counts it.

    Two of these are equal where their poses have equal coordinates, since a pose equals
    only itself.
    """

    base_pose: Pose2Dimensional
    """
    Where the base stands on the floor and which way the robot faces.
    """

    position_threshold: float
    """
    How far the base may be from the position of :attr:`base_pose`, in meters, to count
    as arrived.
    """

    orientation_threshold: float
    """
    How far the base may be turned from the heading of :attr:`base_pose`, in radians, to
    count as arrived.
    """

    @property
    def _identity(
        self,
    ) -> tuple[tuple[float, ...], CartesianFrame3Dimensional | None, float, float]:
        """
        :return: What makes this fact the same statement as another: the coordinates and
            frame of the pose, and the thresholds.
        """
        return (
            tuple(self.base_pose.to_np().tolist()),
            self.base_pose.reference_frame,
            self.position_threshold,
            self.orientation_threshold,
        )

    def __eq__(self, other: object) -> bool:
        """
        :return: Whether `other` is a fact of the same kind with the same pose
            coordinates, frame and thresholds.
        """
        return isinstance(other, RobotAt) and self._identity == other._identity

    def __hash__(self) -> int:
        """
        :return: The hash of what makes this fact equal to another.
        """
        return hash(self._identity)

    def anchored(self, *, context: StatechartContext) -> RobotAt:
        """
        Differs from :meth:`~coraplex.facts.base.Fact.anchored` in expressing
        :attr:`base_pose` in the root of the world, so a pose given relative to the robot
        stays where it was when it was read.
        """
        world = context.world
        if self.base_pose.reference_frame in (None, world.root):
            return self
        return RobotAt(
            base_pose=Pose2Dimensional.from_pose(
                pose=world.transform(
                    spatial_object=self.base_pose.pose, target_frame=world.root
                )
            ),
            position_threshold=self.position_threshold,
            orientation_threshold=self.orientation_threshold,
        )

    def is_true(self, *, context: StatechartContext) -> bool:
        world = context.world
        mobile_base = context.require_extension(
            extension_type=RobotAccess
        ).robot.mobile_base
        facing_pose = mobile_base.pose_facing(heading=self.base_pose)
        if facing_pose.reference_frame is None:
            facing_pose.reference_frame = world.root
        goal = world.transform(spatial_object=facing_pose, target_frame=world.root)
        base = mobile_base.drive.child.global_pose
        distance_along_floor = np.hypot(float(goal.x - base.x), float(goal.y - base.y))
        angle_about_vertical = abs(
            float(sm.shortest_angular_distance(from_angle=base.yaw, to_angle=goal.yaw))
        )
        return (
            distance_along_floor <= self.position_threshold
            and angle_about_vertical <= self.orientation_threshold
        )


@dataclass(kw_only=True, eq=False)
class RobotFacing(RobotStateFact):
    """
    Whether the front of the base of the robot of the context points at
    :attr:`look_target`, of which only the horizontal position matters.

    Two of these are equal where their targets have equal coordinates, since a pose
    equals only itself.
    """

    look_target: Pose3Dimensional
    """
    What the front of the base points at.
    """

    threshold: float
    """
    How far, in radians, the front may be turned away from :attr:`look_target` to count
    as facing it.
    """

    @property
    def _identity(
        self,
    ) -> tuple[tuple[float, ...], CartesianFrame3Dimensional | None, float]:
        """
        :return: What makes this fact the same statement as another: the coordinates and
            frame of the target, and the threshold.
        """
        return (
            tuple(self.look_target.to_np().flatten().tolist()),
            self.look_target.reference_frame,
            self.threshold,
        )

    def __eq__(self, other: object) -> bool:
        """
        :return: Whether `other` is a fact of the same kind with the same target
            coordinates, frame and threshold.
        """
        return isinstance(other, RobotFacing) and self._identity == other._identity

    def __hash__(self) -> int:
        """
        :return: The hash of what makes this fact equal to another.
        """
        return hash(self._identity)

    def anchored(self, *, context: StatechartContext) -> RobotFacing:
        """
        Differs from :meth:`~coraplex.facts.base.Fact.anchored` in expressing
        :attr:`look_target` in the root of the world, so a target given relative to the
        robot stays where it was when it was read.
        """
        world = context.world
        if self.look_target.reference_frame in (None, world.root):
            return self
        return RobotFacing(
            look_target=world.transform(
                spatial_object=self.look_target, target_frame=world.root
            ),
            threshold=self.threshold,
        )

    def is_true(self, *, context: StatechartContext) -> bool:
        world = context.world
        mobile_base = context.require_extension(
            extension_type=RobotAccess
        ).robot.mobile_base
        base = mobile_base.drive.child.global_pose
        target = world.transform(
            spatial_object=self.look_target, target_frame=world.root
        )
        front = base.to_np()[:3, :3] @ mobile_base.forward_axis.to_np()[:3]
        angle_to_target = np.arctan2(float(target.y - base.y), float(target.x - base.x))
        angle_of_front = np.arctan2(front[1], front[0])
        return (
            abs(
                float(
                    sm.shortest_angular_distance(
                        from_angle=angle_of_front, to_angle=angle_to_target
                    )
                )
            )
            <= self.threshold
        )
