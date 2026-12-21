import numpy as np
import pytest

from semantic_digital_twin.datastructures.exceptions import (
    ConnectionNotInJointStateError,
)
from semantic_digital_twin.datastructures.joint_state import JointState
from semantic_digital_twin.testing import (
    StateChangeCounter,
    two_arm_robot_world,
    world_setup,
)

# %% applying a joint state to a world


def test_applying_a_joint_state_announces_one_state_change(two_arm_robot_world):
    world = two_arm_robot_world
    right_joint = world.get_connection_by_name(name="r_joint_1")
    left_joint = world.get_connection_by_name(name="l_joint_1")
    joint_state = JointState.from_mapping(mapping={right_joint: 0.5, left_joint: -0.25})
    counter = StateChangeCounter(_world=world)

    joint_state.apply_to(world=world)

    assert counter.count == 1
    assert right_joint.position == 0.5
    assert left_joint.position == -0.25


def test_applying_a_joint_state_respects_multiplier_and_offset(world_setup):
    world, l1, l2, _, _, _ = world_setup
    prismatic_connection = world.get_connection(parent=l1, child=l2)
    prismatic_connection.multiplier = 2.0
    prismatic_connection.offset = 0.5

    JointState.from_mapping(mapping={prismatic_connection: 1.5}).apply_to(world=world)

    assert prismatic_connection.position == 1.5
    assert world.state[prismatic_connection.raw_dof.id].position == 0.5


# %% reading the target value of one connection


def test_a_joint_state_gives_the_target_value_of_each_of_its_connections(
    two_arm_robot_world,
):
    right_joint = two_arm_robot_world.get_connection_by_name(name="r_joint_1")
    left_joint = two_arm_robot_world.get_connection_by_name(name="l_joint_1")
    joint_state = JointState.from_mapping(mapping={right_joint: 0.5, left_joint: -0.25})

    assert [
        joint_state.target_value(connection=right_joint),
        joint_state.target_value(connection=left_joint),
    ] == [0.5, -0.25]


def test_a_joint_state_has_no_target_value_for_a_connection_it_leaves_out(
    two_arm_robot_world,
):
    right_joint = two_arm_robot_world.get_connection_by_name(name="r_joint_1")
    left_joint = two_arm_robot_world.get_connection_by_name(name="l_joint_1")
    joint_state = JointState.from_mapping(mapping={right_joint: 0.5})

    with pytest.raises(ConnectionNotInJointStateError):
        joint_state.target_value(connection=left_joint)


# %% whether a joint state is achieved


def test_a_rotation_without_limits_is_at_its_target_a_full_turn_away(
    pr2_world_state_reset,
):
    forearm_roll = pr2_world_state_reset.get_connection_by_name(
        name="l_forearm_roll_joint"
    )
    joint_state = JointState.from_mapping(mapping={forearm_roll: 4.2})

    forearm_roll.position = 4.2 - 2 * np.pi

    assert joint_state.is_achieved()


def test_a_joint_is_at_a_target_beyond_its_limit_once_it_reaches_the_limit(
    pr2_world_state_reset,
):
    shoulder_pan = pr2_world_state_reset.get_connection_by_name(
        name="l_shoulder_pan_joint"
    )
    upper_limit = shoulder_pan.dof.limits.upper.position
    joint_state = JointState.from_mapping(mapping={shoulder_pan: upper_limit + 1.0})

    shoulder_pan.position = upper_limit

    assert joint_state.is_achieved()


def test_a_joint_state_is_not_achieved_beyond_the_tolerance(pr2_world_state_reset):
    shoulder_pan = pr2_world_state_reset.get_connection_by_name(
        name="l_shoulder_pan_joint"
    )
    joint_state = JointState.from_mapping(mapping={shoulder_pan: 0.5})

    shoulder_pan.position = 0.5 + 0.05

    assert not joint_state.is_achieved(tolerance=0.01)
    assert joint_state.is_achieved(tolerance=0.1)
