"""
Where the body an end effector holds stands in its tool frame, read when a node starts.
"""

from __future__ import annotations

from dataclasses import dataclass, field

from giskardpy.motion_statechart.forward_kinematics_binding import (
    ForwardKinematicsBinding,
)
from krrood.symbolic_math.float_variable_data import FloatVariableData
from krrood_spatial_math.spatial_types import Vector3Dimensional
from semantic_digital_twin.datastructures.prefixed_name import PrefixedName
from semantic_digital_twin.robots.robot_parts import EndEffector
from semantic_digital_twin.world import World
from semantic_digital_twin.world_description.kinematic_chain import KinematicChain
from semantic_digital_twin.world_description.world_entity import (
    KinematicStructureEntity,
)

# %% binding the held body


@dataclass(kw_only=True)
class HeldBodyBinding:
    """
    The pose of the body :attr:`end_effector` holds in its tool frame, fixed to what it is
    when :meth:`bind_to_held_body` was last called.

    .. warning:: Create it in :meth:`~cramph.node.StatechartNode.set_up`, and keep a
        reference to it in the node, as for a
        :class:`~giskardpy.motion_statechart.forward_kinematics_binding.ForwardKinematicsBinding`.
    """

    end_effector: EndEffector
    """
    The end effector holding the body.
    """

    float_variable_data: FloatVariableData
    """
    The data holding the values of the variables the pose is expressed over.
    """

    name: PrefixedName
    """
    The name the variables of the pose are created under, unique to the node holding
    this binding.
    """

    _tool_T_held_body: ForwardKinematicsBinding = field(init=False, repr=False)
    """
    The pose of the held body in the tool frame.
    """

    def __post_init__(self) -> None:
        """
        Creates the pose over new variables, reading the tool frame as the held body
        until :meth:`bind_to_held_body` is called.
        """
        tool_frame = self.end_effector.tool_frame
        self._tool_T_held_body = ForwardKinematicsBinding(
            name=self.name,
            kinematic_chain=KinematicChain(root=tool_frame, tip=tool_frame),
            float_variable_data=self.float_variable_data,
        )

    def bind_to_tool_frame(self, *, world: World) -> None:
        """
        Reads the tool frame as the held body, so expressions over the pose can be built
        before any body is held.

        :param world: The world the pose is read in.
        """
        self._tool_T_held_body.bind(world=world)

    def bind_to_held_body(
        self, *, fallback: KinematicStructureEntity, world: World
    ) -> None:
        """
        Reads the pose of the body held now.

        :param fallback: The entity whose axes stand for the held body where
            :attr:`end_effector` holds none, as when contact alone carries it.
        :param world: The world the pose is read in.
        """
        held_body = self.end_effector.held_body
        self._tool_T_held_body.change_tip(
            tip=fallback if held_body is None else held_body, world=world
        )

    def express_in_tool_frame(self, *, vector: Vector3Dimensional) -> Vector3Dimensional:
        """
        :param vector: A vector given in the frame of the held body.
        :return: `vector` expressed in the tool frame, over the variables the bound pose
            is expressed over.
        """
        return self._tool_T_held_body.root_T_tip @ vector
