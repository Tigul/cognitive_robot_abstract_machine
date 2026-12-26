# Effects and Contracts of Actions

An action states what it changes in the world and what it needs for that, in its *contract*. A pick-up, for
example, ends with the gripper holding the object. When a plan runs, the contract tells whether an action whose
motion succeeded also achieved what it was for: a gripper that closed beside the object has finished its motion, but
it holds nothing.

This page explains the parts of a contract, when they are checked, and how to give an action a contract. For code to
run, see [](notebooks/action_effects.md).

```{contents}
:local:
:depth: 1
```

## Facts and effects

A *fact* is a statement about the world that is either true or false, such as "the right gripper holds the milk".
Every fact is a dataclass deriving from {class}`~coraplex.facts.base.Fact` and judges itself in
{meth}`~coraplex.facts.base.Fact.is_true`. Two facts of the same type with equal fields are the same statement.

An *effect* is a change to a fact. {class}`~coraplex.plans.contracts.BecomesTrue` says that the fact is true once the
action succeeded, {class}`~coraplex.plans.contracts.BecomesFalse` that it is false.

| Fact | True when |
|---|---|
| {class}`~coraplex.facts.holding.Holding` | an end effector holds a body |
| {class}`~coraplex.facts.supported.Supported` | a body rests on something |
| {class}`~coraplex.facts.opened.Opened` | a drawer or door has moved by more than a share of its travel, a quarter by default |
| {class}`~coraplex.facts.held_upright.HeldUpright` | the body an end effector holds stands upright |
| {class}`~coraplex.facts.robot_at.RobotAt` | the base has arrived at a pose |
| {class}`~coraplex.facts.robot_at.RobotFacing` | the front of the base points at a target |
| {class}`~coraplex.facts.robot_posture.TorsoAt` | the torso is in a given state |
| {class}`~coraplex.facts.robot_posture.ArmsParked`, {class}`~coraplex.facts.robot_posture.AllArmsParked` | the named arms, or all arms, are parked |
| {class}`~coraplex.facts.gripper_configured.GripperConfigured` | a gripper stands in a configuration |

## The parts of a contract

{class}`~coraplex.plans.contracts.Contract` holds five lists:

| Part | The facts in it |
|---|---|
| `world_preconditions` | have to be true about the surroundings before the action starts |
| `robot_preconditions` | have to be true about the robot before the action starts |
| `maintained_facts` | have to be true at the start and stay true while the action runs; the action only watches them |
| `enforced_facts` | may be false at the start; the action makes them true by its own motion and keeps them true |
| `effects` | are changed by the action once it succeeded |

A maintained fact and an enforced fact differ in who is responsible. A stirring action watches that its gripper still
holds the whisk, but no motion of the arm brings a lost whisk back. A carry moves the arm to put the cup upright, so
the cup may be tilted when the carry starts.

## What the actions declare

| Action | Needs | Changes |
|---|---|---|
| `GraspingAction`, `PickUpAction` | | `Holding` becomes true |
| `PlaceAction` | `Holding` | `Holding` becomes false, `Supported` becomes true |
| `OpenAction`, `CloseAction` | | `Opened` becomes true, or false |
| `NavigateAction`, `PathPlanningNavigateAction` | | `RobotAt` becomes true |
| `CarryAction` | | as a drive, and enforces `HeldUpright` for each holding arm |
| `FaceAtAction` | | `RobotFacing` becomes true |
| `MoveTorsoAction`, `ParkArmsAction`, `SetGripperAction` | | `TorsoAt`, `ArmsParked` or `GripperConfigured` becomes true |
| `MixingAction`, `WipingAction`, `PouringAction`, `CuttingAction` | maintain `Holding` of the tool | |

The tool actions have no effects, since the world model does not contain what they change, such as mixed contents.
Actions that only perceive or move the hand, such as `LookAtAction` and `ReachAction`, have no contract.

## Actions made of actions

A composite such as `PickAndPlaceAction` or `TransportAction` derives its contract from its steps with
{meth}`~coraplex.plans.contracts.Contract.from_sequence`:

- A precondition that an earlier step makes true is not needed from outside: a pick-and-place does not need the
  object in the gripper.
- An effect on the same fact replaces the earlier one: after a pick-and-place, `Holding` is false.
- An effect on a fact about the robot's own state, a {class}`~coraplex.facts.base.RobotStateFact`, is dropped as soon
  as a later step has an effect, because that step may move the robot. So a `MoveAndPickUpAction` states that the
  object is held, but not where the base stands.
- Maintained facts are not taken over, since each one matters only while its own step runs.

## When a contract is checked

| Part | Checked | Failure |
|---|---|---|
| Preconditions | when the action starts, with `ContractChecking` | {class}`~coraplex.plans.failures.PreconditionNotMet` |
| Maintained facts | when the action starts, with `ContractChecking`; on every tick, always | `PreconditionNotMet`, {class}`~coraplex.plans.failures.FactBecameFalse` |
| Enforced facts | on every tick from when they are first reached, always; when the action succeeded, with `ContractChecking` | `FactBecameFalse`, {class}`~coraplex.plans.failures.EffectNotAchieved` |
| Effects | when the action succeeded, with `ContractChecking` | `EffectNotAchieved` |

{class}`~coraplex.plans.contracts.ContractChecking` is a context extension. Add one to the context of a plan to have
its contracts checked:

```python
context = StatechartContext.with_extensions(
    world=world, extensions=[RobotAccess(robot=robot), ContractChecking()]
)
```

The trials that ground an underspecified statement always have one, see [](underspecified_grounding.md). A candidate whose
effects are not achieved in its trial is therefore rejected before the robot moves.

`ContractChecking` also keeps a {class}`~coraplex.plans.contracts.FactHistory`: for each fact, when its truth changed
and which action caused it. A change without a cause is one that no action explains, such as an object that slipped
out of the gripper.

```{note}
An effect that names a place relative to something that moves is judged by where that place was when the action
started. A drive to a pose half a meter ahead of the robot, for example, is checked against that place on the floor,
although the frame of the pose has moved along with the robot since.
```

## How holding is judged

Which evidence shows that an object is held depends on how the executor moves the fingers, so the
{class}`~coraplex.facts.holding.HoldingReasoning` in the context decides it. The executors add the one that suits them:

Kinematic simulation
: {class}`~coraplex.facts.holding.ContactOnEveryFinger`. The fingers pass through objects here, so an object counts as
  held when every finger touches it. While an action runs, contact is not read on every tick; the hold is only seen as
  lost once the object is out of the hand's reach.

Physical simulation and real robot
: {class}`~coraplex.facts.holding.FingertipsAtBodyWidth`. The fingers stop on the object here and are sent a little
  past its width. The object counts as held when the fingertips stand as far apart as it is wide and the point halfway
  between them lies in it. Fingers that missed the object close further.

## Changing the contract of one action

The contract follows from the class and the parameters of an action. Where one action is meant to end differently, its
`contract_edits` change it:

| Edit | Changes the contract by |
|---|---|
| {class}`~coraplex.plans.contracts.RemoveEffect` | dropping an effect, which has to be equal to one the contract states |
| {class}`~coraplex.plans.contracts.AddEffect` | adding an effect |
| {class}`~coraplex.plans.contracts.MaintainFact` | adding a fact that has to stay true |
| {class}`~coraplex.plans.contracts.EnforceFact` | adding a fact the action brings about and keeps true |

A place that drops the milk into a box from above, for example, does not leave it supported at the moment it lets go:

```python
PlaceAction(
    arm=arm,
    graspable=milk,
    goal_pose=above_the_box,
    contract_edits=[RemoveEffect(effect=BecomesTrue(fact=Supported(body=milk.root)))],
)
```

In an underspecified statement the object may still be open. A fact cannot name an open object and raises
{class}`~coraplex.facts.exceptions.FactAboutOpenObject`, so state the edit as a statement too. Each candidate then gets
the edit about its own object:

```python
open_milk = variable_from(cartons)
a(PlaceAction)(
    arm=arm,
    graspable=open_milk,
    goal_pose=above_the_box,
    contract_edits=[
        an(RemoveEffect)(effect=a(BecomesTrue)(fact=a(Supported)(body=open_milk.root)))
    ],
)
```

## Giving an action a contract

Inherit {class}`~coraplex.plans.contracts.HasContract` and implement `declared_contract`:

```python
@dataclass(eq=False, repr=False, kw_only=True)
class MoveTorsoAction(HasContract, SequentialAction, HasTorsoStateParameter):

    @property
    def declared_contract(self) -> Contract:
        return Contract(effects=[BecomesTrue(fact=TorsoAt(torso_state=self.torso_state))])
```

- Read only the parameters of the action, never `self.robot`, `self.world` or `self.context`. The contract is also read
  from actions that are not part of a statechart, where these raise.
- Actions that share a contract share a mixin in {mod}`coraplex.robot_plans.contracts`:
  {class}`~coraplex.robot_plans.contracts.TakesHold`, {class}`~coraplex.robot_plans.contracts.UsesHeldTool` and
  {class}`~coraplex.robot_plans.contracts.DerivesContractFromSteps`.
- State an effect only if it is true every time the action succeeded, since an effect that is not achieved fails the
  plan.

## Adding a fact

Put the fact in a module of `coraplex.facts` and declare it with `@dataclass(kw_only=True, unsafe_hash=True)`. The base
class decides what a contract can do with it:

| Base class | Use it for |
|---|---|
| {class}`~coraplex.facts.base.Fact` | preconditions and effects |
| {class}`~coraplex.facts.base.RobotStateFact` | the same, for the robot's own state, which later actions may change |
| {class}`~coraplex.facts.base.ObservableFact` | maintained facts, watched through an expression over the state of the world |
| {class}`~coraplex.facts.base.EnforceableFact` | enforced facts, which also build the motion that makes them true |

A fact about the robot reads it from the context, through
{class}`~coraplex.plans.context_extensions.RobotAccess`, instead of taking it as a field. A fact that names a place in
a frame that moves overrides {meth}`~coraplex.facts.base.Fact.anchored`, so that it keeps naming that place while the
action runs.
