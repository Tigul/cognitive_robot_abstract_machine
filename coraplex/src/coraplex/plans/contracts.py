"""
The contracts of actions: the facts that must hold before an action starts, and the
facts it changes.
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass, field, replace

from typing_extensions import Self

import krrood.symbolic_math.symbolic_math as sm
from coraplex.facts.base import EnforceableFact, Fact, ObservableFact, WatchableFact
from coraplex.plans.exceptions import EffectNotInContract
from coraplex.plans.failures import (
    EffectNotAchieved,
    FactBecameFalse,
    PreconditionNotMet,
)
from coraplex.robot_plans.actions.base import Action
from coraplex.ticked_node import CoraplexTickedNode
from cramph.composites import Parallel
from cramph.context import ContextExtension
from cramph.data_types import LifeCycleValue
from cramph.node import (
    EndedByOwner,
    FailsOnObservingFalse,
    NodeArtifacts,
    StatechartNode,
)
from krrood.patterns.classproperty import classproperty
from krrood.patterns.field_metadata import ParameterizationMetadata

# %% effects


@dataclass(kw_only=True)
class Effect(ABC):
    """
    A change to a fact that an action brings about.
    """

    fact: Fact
    """
    The fact the action changes.
    """

    @classproperty
    @abstractmethod
    def is_true_afterwards(cls) -> bool:
        """
        :return: Whether :attr:`fact` is true once the action succeeded.
        """

    def is_undone_by(self, *, later: Effect) -> bool:
        """
        :param later: An effect of an action that ran after the one with this effect.
        :return: Whether :attr:`fact` is no longer as this effect left it once `later`
            happened: `later` is about the same fact, or :attr:`fact` may be changed by
            later actions.
        """
        return self.fact == later.fact or self.fact.may_be_changed_by_later_actions


@dataclass(kw_only=True)
class BecomesTrue(Effect):
    """
    The action makes its fact true.
    """

    @classproperty
    def is_true_afterwards(cls) -> bool:
        return True


@dataclass(kw_only=True)
class BecomesFalse(Effect):
    """
    The action makes its fact false.
    """

    @classproperty
    def is_true_afterwards(cls) -> bool:
        return False


# %% the contract of an action


@dataclass(kw_only=True)
class Contract:
    """
    What must hold before an action starts, what it keeps true while it runs, and what
    it changes.
    """

    world_preconditions: list[Fact] = field(default_factory=list)
    """
    The facts about the surroundings that must hold before the action starts.
    """

    robot_preconditions: list[Fact] = field(default_factory=list)
    """
    The facts about the robot that must hold before the action starts.
    """

    maintained_facts: list[WatchableFact] = field(default_factory=list)
    """
    The facts that must be true when the action starts and stay true for as long as it
    runs, which the action only watches.
    """

    enforced_facts: list[EnforceableFact] = field(default_factory=list)
    """
    The facts the action makes true by its own motion, which need not be true when it
    starts, and keeps true for as long as it runs.
    """

    effects: list[Effect] = field(default_factory=list)
    """
    The facts the action changes once it succeeded.
    """

    @classmethod
    def from_sequence(cls, *, contracts: list[Contract]) -> Self:
        """
        :param contracts: The contracts of actions that run one after another.
        :return: What the whole sequence needs and changes: the preconditions that no
            earlier action establishes, and the effects that no later action undoes. A
            later action undoes a fact about the robot's state whenever it has an effect.
            Maintained facts are not carried over, since each holds only while its own
            action runs.
        """
        world_preconditions: list[Fact] = []
        robot_preconditions: list[Fact] = []
        effects: list[Effect] = []
        for contract in contracts:
            world_preconditions.extend(
                fact
                for fact in contract.world_preconditions
                if BecomesTrue(fact=fact) not in effects
                and fact not in world_preconditions
            )
            robot_preconditions.extend(
                fact
                for fact in contract.robot_preconditions
                if BecomesTrue(fact=fact) not in effects
                and fact not in robot_preconditions
            )
            effects_of_contract = contract.effects_checked_afterwards
            effects = [
                earlier
                for earlier in effects
                if not any(
                    earlier.is_undone_by(later=effect) for effect in effects_of_contract
                )
            ]
            effects.extend(effects_of_contract)
        return cls(
            world_preconditions=world_preconditions,
            robot_preconditions=robot_preconditions,
            effects=effects,
        )

    @property
    def effects_checked_afterwards(self) -> list[Effect]:
        """
        :return: :attr:`effects`, and for each of :attr:`enforced_facts` the effect that
            it is true once the action succeeded.
        """
        return [
            *self.effects,
            *[BecomesTrue(fact=fact) for fact in self.enforced_facts],
        ]


# %% editing the contract of one action


@dataclass(kw_only=True)
class ContractEdit(ABC):
    """
    A change to the contract one action declares, such as a place that lets go of its
    object above where it lands and so does not leave it supported.
    """

    @abstractmethod
    def edit_contract(self, *, contract: Contract) -> Contract:
        """
        :param contract: The contract to change, which stays as it is.
        :return: A copy of `contract` with this change made.
        """


@dataclass(kw_only=True)
class RemoveEffect(ContractEdit):
    """
    Drops an effect from the contract, so it is no longer checked.
    """

    effect: Effect
    """
    The effect to drop, equal to one the contract states.
    """

    def edit_contract(self, *, contract: Contract) -> Contract:
        """
        :raises EffectNotInContract: If `contract` states no effect equal to
            :attr:`effect`.
        """
        if self.effect not in contract.effects:
            raise EffectNotInContract(effect=self.effect, contract=contract)
        return replace(
            contract,
            effects=[effect for effect in contract.effects if effect != self.effect],
        )


@dataclass(kw_only=True)
class AddEffect(ContractEdit):
    """
    Adds an effect to the contract, which is checked like those the action declares.
    """

    effect: Effect
    """
    The effect to add.
    """

    def edit_contract(self, *, contract: Contract) -> Contract:
        return replace(contract, effects=[*contract.effects, self.effect])


@dataclass(kw_only=True)
class MaintainFact(ContractEdit):
    """
    Adds a fact the action has to keep true from its start to its end.
    """

    fact: WatchableFact
    """
    The fact to keep true.
    """

    def edit_contract(self, *, contract: Contract) -> Contract:
        return replace(
            contract, maintained_facts=[*contract.maintained_facts, self.fact]
        )


@dataclass(kw_only=True)
class EnforceFact(ContractEdit):
    """
    Adds a fact the action makes true by its own motion and keeps true until its end.
    """

    fact: EnforceableFact
    """
    The fact to enforce.
    """

    def edit_contract(self, *, contract: Contract) -> Contract:
        return replace(contract, enforced_facts=[*contract.enforced_facts, self.fact])


# %% actions with a contract


@dataclass(eq=False, repr=False, kw_only=True)
class HasContract(Action, ABC):
    """
    An action that states what must hold before it starts, what it keeps true while it
    runs, and what it changes.

    The contract is read from the action's parameters only. Only where the context holds
    a :class:`ContractChecking` is more than the facts kept true checked.
    """

    contract_edits: list[ContractEdit] = field(
        default_factory=list,
        metadata=ParameterizationMetadata(parameterize=False).as_dict(),
    )
    """
    The changes made to the contract this action declares, in the order they are made.
    """

    @property
    @abstractmethod
    def declared_contract(self) -> Contract:
        """
        :return: The contract every action of this class declares for the parameters of
            this one, before :attr:`contract_edits`.
        """

    @property
    def contract(self) -> Contract:
        """
        :return: The contract this action is held to: :attr:`declared_contract` with
            each of :attr:`contract_edits` made in turn.
        """
        contract = self.declared_contract
        for contract_edit in self.contract_edits:
            contract = contract_edit.edit_contract(contract=contract)
        return contract

    def create_monitors(self) -> list[StatechartNode]:
        """
        Differs from :meth:`~coraplex.robot_plans.actions.base.Action.create_monitors`
        in watching each of the maintained facts of :attr:`contract` and in running the
        motion that enforces each of its enforced facts, and watching it from then on.
        """
        contract = self.contract
        return [
            *super().create_monitors(),
            *[
                fact.create_watcher(context=self.context)
                for fact in contract.maintained_facts
            ],
            *[
                EnforcedFactStaysTrue(
                    name=f"{self.name}/enforce_{type(fact).__name__}",
                    nodes=[
                        fact.build_enforcement(context=self.context),
                        fact.create_watcher(context=self.context),
                    ],
                )
                for fact in contract.enforced_facts
            ],
        ]

    def on_start(self) -> None:
        """
        Differs from :meth:`~coraplex.robot_plans.actions.base.Action.on_start` in
        checking the preconditions where the context asks for it.
        """
        super().on_start()
        checking = self.context.get_extension(extension_type=ContractChecking)
        if checking is not None:
            checking.anchor_effects(action=self)
            checking.raise_unless_preconditions_hold(action=self)

    def on_end(self) -> None:
        """
        Differs from :meth:`~coraplex.robot_plans.actions.base.Action.on_end` in
        checking the effects of an action that succeeded, where the context asks for it.
        """
        super().on_end()
        checking = self.context.get_extension(extension_type=ContractChecking)
        if checking is not None and self.life_cycle_state == LifeCycleValue.SUCCEEDED:
            checking.raise_unless_effects_hold(action=self)


# %% the history of facts


@dataclass(kw_only=True)
class TruthChange:
    """
    A moment a fact was seen with another truth value than the one seen before.
    """

    is_true: bool
    """
    Whether the fact became true rather than false.
    """

    tick: int
    """
    The tick of the statechart the new truth value was seen at.
    """

    cause: Action | None
    """
    The action whose effect the change was, ``None`` where no action explains it, as
    when a fact is first checked or an object slips out of a gripper.
    """


@dataclass(kw_only=True)
class FactTimeline:
    """
    How the truth of one statement changed while a statechart ran.
    """

    fact: Fact
    """
    The instance of the statement that every contract naming it is checked through.
    """

    changes: list[TruthChange] = field(default_factory=list)
    """
    The changes, oldest first.
    """

    def record(self, *, change: TruthChange) -> None:
        """
        Appends `change`, unless :attr:`fact` was last seen with the same truth value.
        """
        if self.changes and self.changes[-1].is_true == change.is_true:
            return
        self.changes.append(change)


@dataclass(kw_only=True)
class FactHistory:
    """
    The statements the contracts in a statechart named, each kept once, with how their
    truth changed.
    """

    timelines: dict[Fact, FactTimeline] = field(default_factory=dict)
    """
    The timeline of each statement, under the statement.
    """

    def track(self, *, fact: Fact) -> FactTimeline:
        """
        :return: The timeline of the statement `fact` makes, begun with `fact` as its
            instance if no contract named that statement before.
        """
        if fact not in self.timelines:
            self.timelines[fact] = FactTimeline(fact=fact)
        return self.timelines[fact]

    def record_loss(self, *, fact: Fact, tick: int) -> None:
        """
        Records that `fact` was seen false without an action that explains it.

        :param tick: The tick of the statechart it was seen at.
        """
        self.track(fact=fact).record(
            change=TruthChange(is_true=False, tick=tick, cause=None)
        )


# %% checking contracts while a plan runs


@dataclass(kw_only=True)
class ContractChecking(ContextExtension):
    """
    Checks the contract of every action in a statechart that has one, when the action
    starts and when it succeeds, and records what it sees in :attr:`history`.
    """

    history: FactHistory = field(default_factory=FactHistory)
    """
    The statements checked so far and how their truth changed.
    """

    anchored_effects: dict[HasContract, dict[Fact, Fact]] = field(default_factory=dict)
    """
    For each action that started, each fact of its effects as the action anchored it
    when it started.
    """

    def anchor_effects(self, *, action: HasContract) -> None:
        """
        Remembers the facts of the effects of `action` as they are anchored now, since
        they are judged by that when `action` succeeds.
        """
        self.anchored_effects[action] = {
            effect.fact: effect.fact.anchored(context=action.context)
            for effect in action.contract.effects_checked_afterwards
        }

    def raise_unless_preconditions_hold(self, *, action: HasContract) -> None:
        """
        :param action: The action that is starting.
        :raises PreconditionNotMet: If one of its preconditions or the facts it keeps
            true is not true.
        """
        contract = action.contract
        for fact in [
            *contract.world_preconditions,
            *contract.robot_preconditions,
            *contract.maintained_facts,
        ]:
            if not self._record_truth(
                fact=fact, action=action, expected_truth=True, cause=None
            ):
                raise PreconditionNotMet(action=action, fact=fact)

    def raise_unless_effects_hold(self, *, action: HasContract) -> None:
        """
        :param action: The action that succeeded.
        :raises EffectNotAchieved: If one of its effects was not achieved.
        """
        for effect in action.contract.effects_checked_afterwards:
            if not self._record_truth(
                fact=self.anchored_effects[action][effect.fact],
                action=action,
                expected_truth=effect.is_true_afterwards,
                cause=action,
            ):
                raise EffectNotAchieved(action=action, effect=effect)

    def _record_truth(
        self,
        *,
        fact: Fact,
        action: HasContract,
        expected_truth: bool,
        cause: HasContract | None,
    ) -> bool:
        """
        Judges the shared instance of `fact` in the context of `action`, and records its
        truth with `cause` if it is as expected, otherwise with no cause.

        :return: Whether `fact` has `expected_truth`.
        """
        timeline = self.history.track(fact=fact)
        is_true = timeline.fact.is_true(context=action.context)
        is_as_expected = is_true == expected_truth
        timeline.record(
            change=TruthChange(
                is_true=is_true,
                tick=action.context.tick_count,
                cause=cause if is_as_expected else None,
            )
        )
        return is_as_expected


# %% keeping a fact true while a plan runs


@dataclass(eq=False, repr=False, kw_only=True)
class FactWatcher(CoraplexTickedNode, FailsOnObservingFalse, EndedByOwner, ABC):
    """
    Observes True while :attr:`fact` is not seen false, so the nodes running beside it
    can still reach their goals, and fails on the tick it is seen false.
    """

    fact: WatchableFact
    """
    The fact that has to stay true while this node runs.
    """

    def on_end(self) -> None:
        """
        Differs from :meth:`~cramph.node.StatechartNode.on_end` in recording a failure
        in the history of the context's :class:`ContractChecking`, if it has one.

        :raises FactBecameFalse: If this node failed, as :attr:`fact` was seen false.
        """
        super().on_end()
        if self.life_cycle_state != LifeCycleValue.FAILED:
            return
        checking = self.context.get_extension(extension_type=ContractChecking)
        if checking is not None:
            checking.history.record_loss(fact=self.fact, tick=self.context.tick_count)
        raise FactBecameFalse(fact=self.fact)


@dataclass(eq=False, repr=False, kw_only=True)
class FactStaysTrue(FactWatcher):
    """
    A :class:`FactWatcher` seeing the fact false where its observation says so.
    """

    fact: ObservableFact
    """
    The fact that has to stay true while this node runs.
    """

    def build_artifacts(self) -> NodeArtifacts:
        """
        :return: Artifacts observing true unless :attr:`fact` is seen false.
        """
        seen = self.fact.build_observation(context=self.context)
        return NodeArtifacts(
            observation=sm.if_greater(
                seen,
                sm.Scalar.const_false(),
                sm.Scalar.const_true(),
                sm.Scalar.const_false(),
            )
        )


@dataclass(repr=False, eq=False, kw_only=True)
class EnforcedFactStaysTrue(CoraplexTickedNode, Parallel):
    """
    Runs the motion that enforces a fact beside the watcher of that fact, which starts
    once the motion observed True, so the fact may be false until then.

    Its first node is the motion and its second the :class:`FactWatcher`. The watcher
    fails this node, and with it the action, as soon as it sees the fact false again.
    """

    def _wire_children(self) -> None:
        """
        Starts the watcher once the motion observes True.
        """
        motion, watcher = self.nodes
        watcher.start_condition = motion.observes_true
