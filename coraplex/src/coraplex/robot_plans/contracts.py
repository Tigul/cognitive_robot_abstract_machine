"""
Contracts that several robot actions share: the facts they need before they start and
the effects they bring about.
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass

from coraplex.facts.base import Fact, ObservableFact
from coraplex.plans.contracts import (
    BecomesTrue,
    Effect,
    HasContract,
)
from coraplex.facts.holding import Holding
from coraplex.robot_plans.mixins import HasGraspChoice

# %% taking hold


@dataclass(eq=False, repr=False, kw_only=True)
class TakesHold(HasContract, HasGraspChoice, ABC):
    """
    An action that ends with its arm holding the object its grasp is on.
    """

    @property
    def world_preconditions(self) -> list[Fact]:
        return []

    @property
    def robot_preconditions(self) -> list[Fact]:
        return []

    @property
    def maintained_facts(self) -> list[ObservableFact]:
        return []

    @property
    def effects(self) -> list[Effect]:
        return [
            BecomesTrue(
                fact=Holding(
                    end_effector=self.arm.end_effector, body=self.grasp.graspable.root
                )
            )
        ]


# %% working with a held tool


@dataclass(eq=False, repr=False, kw_only=True)
class UsesHeldTool(HasContract, ABC):
    """
    An action working with a tool that its arm has to hold from its start to its end.
    """

    @property
    @abstractmethod
    def tool_hold(self) -> Holding:
        """
        :return: The fact that the arm of the action holds the tool it works with.
        """

    @property
    def world_preconditions(self) -> list[Fact]:
        return []

    @property
    def robot_preconditions(self) -> list[Fact]:
        return []

    @property
    def maintained_facts(self) -> list[ObservableFact]:
        return [self.tool_hold]

    @property
    def effects(self) -> list[Effect]:
        # what working with a tool changes, such as mixed or poured contents, is not
        # part of the world model
        return []
