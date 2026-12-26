---
jupyter:
  jupytext:
    text_representation:
      extension: .md
      format_name: markdown
      format_version: '1.3'
      jupytext_version: 1.16.3
  kernelspec:
    display_name: Python 3 (ipykernel)
    language: python
    name: python3
---

# Effects of Actions

An action states in its contract what it changes: a pick-up ends with the object held, a place with
the object released and resting on something. This example reads such contracts, checks them while a
plan runs, changes the contract of a single action, and adds a fact of its own.

The concept page [Effects and Contracts of Actions](../action_contracts.md) explains the ideas behind it.

# Setup a World

```python
from coraplex.plans.context_extensions import RobotAccess
from coraplex.plans.contracts import ContractChecking
from coraplex.plans.executors import KinematicallySimulatedPlanExecutor
from coraplex.testing import setup_world
from cramph.context import StatechartContext
from cramph.statechart import Statechart
from semantic_digital_twin.robots.pr2 import PR2
from semantic_digital_twin.semantic_annotations.semantic_annotations import Milk

world = setup_world()
pr2 = PR2.from_world(world=world)
milk = world.get_semantic_annotations_by_type(semantic_annotation_type=Milk)[0]
grasp = milk.grasp_candidates()[0]
```

## Reading a Contract

The contract of an action follows from its parameters, so it can be read before the action runs:

```python
from coraplex.robot_plans.actions.core.pick_up import PickUpAction

pick_up = PickUpAction(grasp_candidate=grasp, arm=pr2.right_arm)


def show_effects(action):
    for effect in action.contract.effects:
        print(type(effect).__name__, type(effect.fact).__name__)


show_effects(pick_up)
```

A place needs the object in its gripper, releases it and leaves it resting on something:

```python
from coraplex.robot_plans.actions.core.placing import PlaceAction

place = PlaceAction(
    arm=pr2.right_arm, graspable=milk, goal_pose=milk.root.global_pose
)

print([type(fact).__name__ for fact in place.contract.robot_preconditions])
show_effects(place)
```

## Checking Contracts While a Plan Runs

Preconditions and effects are checked where the context of the plan holds a `ContractChecking`. The
helper below runs an action in front of the counter the milk stands on, and returns how the plan
ended together with the checking that watched it:

```python
from coraplex.robot_plans.actions.core.navigation import NavigateAction
from coraplex.robot_plans.actions.core.robot_body import ParkArmsAction
from cramph.composites import Sequence
from krrood_spatial_math.spatial_types_2_dimensional import Pose2Dimensional


def attempt_at_the_counter(*actions):
    checking = ContractChecking()
    executor = KinematicallySimulatedPlanExecutor(
        context=StatechartContext.with_extensions(
            world=world, extensions=[RobotAccess(robot=pr2), checking]
        )
    )
    statechart = Statechart(context=executor.context)
    statechart.add_node(
        node=Sequence(
            nodes=[
                ParkArmsAction(arms=pr2.all_arms),
                NavigateAction(
                    planar_goal_pose=Pose2Dimensional.from_xy_yaw(
                        x=1.5, y=2.4, reference_frame=world.root
                    )
                ),
                *actions,
            ]
        )
    )
    executor.compile(statechart=statechart)
    return executor.attempt(), checking
```

A grasp 25 cm above the milk closes on air. The motion itself succeeds, but its effect is missing, so
the plan fails and names the action and the effect:

```python
from krrood_spatial_math.spatial_types import Pose3Dimensional
from semantic_digital_twin.grasping.grasp_candidates import GraspCandidate

above_the_milk = GraspCandidate(
    graspable=milk,
    grasp_pose=Pose3Dimensional.from_xyz_rpy(z=0.25, reference_frame=milk.root),
)

outcome, _ = attempt_at_the_counter(
    PickUpAction(grasp_candidate=above_the_milk, arm=pr2.right_arm)
)
print(outcome.failure)
```

## Changing the Contract of One Action

Letting go of the milk 20 cm above the counter breaks the contract of a place, since the milk then
rests on nothing. Where that is intended, `RemoveEffect` drops the effect for that one action:

```python
from coraplex.facts.supported import Supported
from coraplex.plans.contracts import BecomesTrue, RemoveEffect

x, y, z = (float(value) for value in milk.root.global_pose.position.to_np()[:3])
in_the_air = Pose3Dimensional.from_xyz_rpy(
    x=x, y=y, z=z + 0.2, reference_frame=world.root
)

drop = PlaceAction(
    arm=pr2.right_arm,
    graspable=milk,
    goal_pose=in_the_air,
    contract_edits=[RemoveEffect(effect=BecomesTrue(fact=Supported(body=milk.root)))],
)
show_effects(drop)

outcome, checking = attempt_at_the_counter(pick_up, drop)
outcome.raise_if_failed()
```

## The History of a Fact

The checking remembers each fact the contracts named, when its truth changed and which action caused
the change. A change without a cause is one no action explains, such as the first look at a fact or an
object slipping out of the gripper:

```python
for timeline in checking.history.timelines.values():
    print(type(timeline.fact).__name__)
    for change in timeline.changes:
        cause = change.cause.name if change.cause is not None else "no action"
        print(f"   tick {change.tick}: {change.is_true}, caused by {cause}")
```

## A Fact of Your Own

A fact is a dataclass that judges itself in the context of a statechart. Declared with
`unsafe_hash=True`, two facts with equal fields are the same statement:

```python
from dataclasses import dataclass

from coraplex.facts.base import Fact
from semantic_digital_twin.world_description.world_entity import Body


@dataclass(kw_only=True, unsafe_hash=True)
class HigherThan(Fact):
    """
    Whether the origin of a body is higher above the world's root than a height.
    """

    body: Body
    """
    The body whose height is judged.
    """

    height: float
    """
    The height in meters.
    """

    def is_true(self, *, context):
        return float(self.body.global_pose.position.z) > self.height
```

`AddEffect` holds a single action to it. The milk now hangs 20 cm above the counter, and this place
is asked to leave it higher than it does:

```python
from coraplex.plans.contracts import AddEffect

back_on_the_counter = Pose3Dimensional.from_xyz_rpy(
    x=x, y=y, z=z, reference_frame=world.root
)

outcome, _ = attempt_at_the_counter(
    PickUpAction(grasp_candidate=grasp, arm=pr2.right_arm),
    PlaceAction(
        arm=pr2.right_arm,
        graspable=milk,
        goal_pose=back_on_the_counter,
        contract_edits=[
            AddEffect(effect=BecomesTrue(fact=HigherThan(body=milk.root, height=z + 0.1)))
        ],
    ),
)
print(outcome.failure)
```
