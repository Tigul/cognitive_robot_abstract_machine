"""
Actions that turn the robot towards a target and look at it.
"""

from __future__ import annotations

from dataclasses import dataclass


from cramph.node import StatechartNode
from coraplex.robot_plans.actions.base import Action, SequentialAction
from coraplex.robot_plans.contracts import DerivesContractFromSteps
from coraplex.robot_plans.actions.core.navigation import FaceAtAction, LookAtAction


@dataclass(eq=False, repr=False, kw_only=True)
class FaceAndLookAtAction(DerivesContractFromSteps, SequentialAction):
    """
    Turns the robot's base towards a target, then looks at it.
    """

    face_at: FaceAtAction
    """
    The turn of the base towards the target.
    """

    look_at: LookAtAction
    """
    The look at the target once the base faces it.
    """

    @property
    def step_actions(self) -> list[Action]:
        return [self.face_at, self.look_at]

    def create_steps(self) -> list[StatechartNode]:
        return self.step_actions
