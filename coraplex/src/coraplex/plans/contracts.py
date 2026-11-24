"""
The contracts of actions: the facts that must hold before an action starts, and the
facts it changes.
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass

from coraplex.plans.failures import EffectNotAchieved, PreconditionNotMet
from coraplex.robot_plans.actions.base import Action
from cramph.context import ContextExtension, StatechartContext
from cramph.data_types import LifeCycleValue
from krrood.entity_query_language.predicate import Predicate
from krrood.patterns.classproperty import classproperty

# %% facts and effects


@dataclass(kw_only=True, eq=False)
class Fact(Predicate, ABC):
    """
    A statement about the world that the contract of an action can name.

    Two facts of the same type with equal fields are the same statement, so every
    concrete fact is declared with ``@dataclass(kw_only=True, unsafe_hash=True)``.
    """

    def is_true(self, *, context: StatechartContext) -> bool:
        """
        :param context: The context of the statechart the fact is checked in.
        :return: Whether the fact is true as `context` judges it, which by default is the
            fact's own evaluation.
        """
        return self()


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

    def is_achieved(self, *, context: StatechartContext) -> bool:
        """
        :param context: The context of the statechart the action succeeded in.
        :return: Whether :attr:`fact` is as the effect says, as `context` judges it.
        """
        return self.fact.is_true(context=context) == self.is_true_afterwards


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


@dataclass(eq=False, repr=False, kw_only=True)
class HasContract(Action, ABC):
    """
    An action that states what must hold before it starts and what it changes.

    The contract is read from the action's parameters only, so it can be read on every
    candidate a statement produces, before any of them joins a statechart. It is
    checked while the action runs only where the context holds a
    :class:`ContractChecking`.
    """

    @property
    @abstractmethod
    def world_preconditions(self) -> list[Fact]:
        """
        :return: The facts about the surroundings that must hold before the action
            starts.
        """

    @property
    @abstractmethod
    def robot_preconditions(self) -> list[Fact]:
        """
        :return: The facts about the robot that must hold before the action starts.
        """

    @property
    @abstractmethod
    def effects(self) -> list[Effect]:
        """
        :return: The facts the action changes once it succeeded.
        """

    def on_start(self) -> None:
        """
        Differs from :meth:`~coraplex.robot_plans.actions.base.Action.on_start` in
        checking the preconditions where the context asks for it.
        """
        super().on_start()
        checking = self.context.get_extension(extension_type=ContractChecking)
        if checking is not None:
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


# %% checking contracts while a plan runs


@dataclass(kw_only=True)
class ContractChecking(ContextExtension):
    """
    Checks the contract of every action in a statechart that has one, when the action
    starts and when it succeeds.
    """

    def raise_unless_preconditions_hold(self, *, action: HasContract) -> None:
        """
        :param action: The action that is starting.
        :raises PreconditionNotMet: If one of its preconditions does not hold.
        """
        for fact in [*action.world_preconditions, *action.robot_preconditions]:
            if not fact.is_true(context=action.context):
                raise PreconditionNotMet(action=action, fact=fact)

    def raise_unless_effects_hold(self, *, action: HasContract) -> None:
        """
        :param action: The action that succeeded.
        :raises EffectNotAchieved: If one of its effects was not achieved.
        """
        for effect in action.effects:
            if not effect.is_achieved(context=action.context):
                raise EffectNotAchieved(action=action, effect=effect)
