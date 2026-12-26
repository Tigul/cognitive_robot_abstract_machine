"""
Whether the body an end effector holds stands upright.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

import krrood.symbolic_math.symbolic_math as sm
from coraplex.facts.base import EnforceableFact, RobotStateFact
from coraplex.plans.context_extensions import RobotAccess
from coraplex.plans.contracts import FactWatcher
from cramph.context import StatechartContext
from cramph.node import NodeArtifacts, StatechartNode
from giskardpy.motion_statechart.held_body_binding import HeldBodyBinding
from giskardpy.motion_statechart.tasks.align_planes import (
    AlignPlanes,
    KeepHeldBodyUpright,
)
from krrood_spatial_math.spatial_types import Vector3Dimensional
from semantic_digital_twin.datastructures.prefixed_name import PrefixedName
from semantic_digital_twin.exceptions import NothingHeld
from semantic_digital_twin.robots.robot_parts import EndEffector

# %% the fact


@dataclass(kw_only=True, unsafe_hash=True)
class HeldUpright(RobotStateFact, EnforceableFact):
    """
    Whether the body an end effector holds has its z-axis along the z-axis of the world.

    It names the end effector, not the body, since the body may be picked up only after
    the action naming this fact was planned.
    """

    end_effector: EndEffector
    """
    The end effector holding the body.
    """

    threshold: float = AlignPlanes.threshold
    """
    The angle in radians between the z-axes of the body and the world within which the
    body counts as upright.
    """

    def is_true(self, *, context: StatechartContext) -> bool:
        """
        :raises NothingHeld: If no body hangs below the tool frame of the end effector.
        """
        held_body = self.end_effector.held_body
        if held_body is None:
            raise NothingHeld(end_effector=self.end_effector)
        z_in_world = held_body.global_pose.to_np()[2, 2]
        return float(np.arccos(np.clip(z_in_world, -1.0, 1.0))) <= self.threshold

    def create_watcher(self, *, context: StatechartContext) -> StatechartNode:
        """
        Differs from :meth:`WatchableFact.create_watcher` in reading the held body when
        the node starts.
        """
        return HeldBodyStaysUpright(fact=self)

    def build_enforcement(self, *, context: StatechartContext) -> StatechartNode:
        """
        Differs from :meth:`EnforceableFact.build_enforcement` in a task that observes
        True while the held body is within :attr:`threshold` of upright.
        """
        return KeepHeldBodyUpright(
            root_link=context.require_extension(extension_type=RobotAccess).robot.root,
            end_effector=self.end_effector,
            threshold=self.threshold,
        )


# %% watching it


@dataclass(eq=False, repr=False, kw_only=True)
class HeldBodyStaysUpright(FactWatcher):
    """
    A :class:`~coraplex.plans.contracts.FactWatcher` for :class:`HeldUpright`, seeing it
    false once the body held when the node starts is tilted past the threshold.
    """

    fact: HeldUpright
    """
    The fact that has to stay true while this node runs.
    """

    held_body_binding: HeldBodyBinding = field(init=False, repr=False)
    """
    The pose of the held body in the tool frame, bound when this node starts.
    """

    def set_up(self) -> None:
        """
        Creates the binding the observation is expressed over.
        """
        super().set_up()
        self.held_body_binding = HeldBodyBinding(
            end_effector=self.fact.end_effector,
            name=PrefixedName(name="tool_T_held_body", prefix=str(self.name)),
            float_variable_data=self.context.float_variable_data,
        )
        self.held_body_binding.bind_to_tool_frame(world=self.context.world)

    def on_start(self) -> None:
        """
        Binds the pose of the body held now, or of the root of the world if none is.
        """
        super().on_start()
        self.held_body_binding.bind_to_held_body(
            fallback=self.context.world.root, world=self.context.world
        )

    def build_artifacts(self) -> NodeArtifacts:
        """
        :return: Artifacts observing true while the angle between the z-axis of the held
            body and the z-axis of the world is within the threshold of the fact.
        """
        world = self.context.world
        root_R_tool = world.compose_forward_kinematics_expression(
            root=world.root, tip=self.fact.end_effector.tool_frame
        ).rotation
        root_V_body_z = root_R_tool @ self.held_body_binding.express_in_tool_frame(
            vector=Vector3Dimensional.Z()
        )
        tilt = root_V_body_z.angle_between(
            other=Vector3Dimensional.Z(reference_frame=world.root)
        )
        return NodeArtifacts(
            observation=sm.if_greater(
                tilt,
                self.fact.threshold,
                sm.Scalar.const_false(),
                sm.Scalar.const_true(),
            )
        )
