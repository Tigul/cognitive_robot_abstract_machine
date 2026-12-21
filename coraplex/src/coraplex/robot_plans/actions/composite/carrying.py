"""
Driving the robot's base with what it holds kept upright.
"""

from __future__ import annotations

from dataclasses import dataclass, replace

from coraplex.facts.held_upright import HeldUpright
from coraplex.plans.contracts import Contract
from coraplex.robot_plans.actions.core.navigation import NavigateAction
from coraplex.robot_plans.actions.core.robot_body import ParkArmsAction
from cramph.composites import Parallel
from cramph.node import StatechartNode
from giskardpy.motion_statechart.tasks.align_planes import AlignPlanes
from semantic_digital_twin.robots.robot_parts import Arm

# %% driving with held objects upright


@dataclass(eq=False, repr=False, kw_only=True)
class CarryAction(NavigateAction):
    """
    Drives the robot's base to a pose while every object :attr:`holding_arms` hold is
    turned upright and kept so, and every other arm is parked.
    """

    holding_arms: list[Arm]
    """
    The arms holding an object during the drive, even if they pick it up only just
    before it.
    """

    upright_threshold: float = AlignPlanes.threshold
    """
    Angle in radians between a held object's z-axis and the world's z-axis within which
    the object counts as upright.
    """

    @property
    def declared_contract(self) -> Contract:
        """
        Differs from :attr:`DrivesBase.declared_contract` in enforcing that what each of
        :attr:`holding_arms` holds is upright.
        """
        return replace(
            super().declared_contract,
            enforced_facts=[
                HeldUpright(
                    end_effector=arm.end_effector, threshold=self.upright_threshold
                )
                for arm in self.holding_arms
            ],
        )

    def create_goal(self) -> StatechartNode:
        """
        Differs from :meth:`NavigateAction.create_goal` in parking every arm that holds
        nothing while the base drives.
        """
        drive = super().create_goal()
        free_arms = [arm for arm in self.robot.all_arms if arm not in self.holding_arms]
        if not free_arms:
            return drive
        return Parallel(
            name=f"{self.name}/drive_and_park",
            nodes=[drive, ParkArmsAction(arms=free_arms)],
        )
