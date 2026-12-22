"""
Contracts that several robot actions share: the facts they need before they start and
the effects they bring about.
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass

from coraplex.plans.contracts import BecomesTrue, Contract, HasContract
from coraplex.facts.holding import Holding
from coraplex.robot_plans.actions.base import Action
from coraplex.robot_plans.mixins import HasArmParameter, HasGraspCandidateParameter

# %% taking hold


@dataclass(eq=False, repr=False, kw_only=True)
class TakesHold(HasContract, HasGraspCandidateParameter, HasArmParameter, ABC):
    """
    An action that ends with its arm holding the object its grasp is on.
    """

    @property
    def declared_contract(self) -> Contract:
        return Contract(
            effects=[
                BecomesTrue(
                    fact=Holding(
                        end_effector=self.arm.end_effector,
                        body=self.grasp_candidate.graspable.root,
                    )
                )
            ]
        )


# %% an action made of actions


@dataclass(eq=False, repr=False, kw_only=True)
class DerivesContractFromSteps(HasContract, ABC):
    """
    An action that runs other actions as its steps and declares what they declare, in the
    order they run.
    """

    @property
    @abstractmethod
    def step_actions(self) -> list[Action]:
        """
        :return: The steps of this action that are actions of their own, in the order
            they run.
        """

    @property
    def declared_contract(self) -> Contract:
        return Contract.from_sequence(
            contracts=[
                step.contract
                for step in self.step_actions
                if isinstance(step, HasContract)
            ]
        )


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
    def declared_contract(self) -> Contract:
        # what working with a tool changes, such as mixed or poured contents, is not
        # part of the world model, so it has no effects
        return Contract(maintained_facts=[self.tool_hold])
