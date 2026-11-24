"""
Contracts that several robot actions share: the facts they need before they start and
the effects they bring about.
"""

from __future__ import annotations

from abc import ABC
from dataclasses import dataclass

from coraplex.plans.contracts import BecomesTrue, Effect, Fact, HasContract
from coraplex.robot_plans.holding import Holding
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
    def effects(self) -> list[Effect]:
        return [
            BecomesTrue(
                fact=Holding(
                    end_effector=self.arm.end_effector, body=self.grasp.graspable.root
                )
            )
        ]
