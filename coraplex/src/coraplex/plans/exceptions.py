"""
Exceptions raised when a plan is put together wrongly, as opposed to the failures of
:mod:`coraplex.plans.failures` a running plan can recover from.
"""

from __future__ import annotations

from dataclasses import dataclass

from typing_extensions import TYPE_CHECKING

from krrood.exceptions import DataclassException

if TYPE_CHECKING:
    from coraplex.plans.contracts import Contract, RemoveEffect

# %% editing contracts


@dataclass(kw_only=True)
class EffectNotInContract(DataclassException):
    """
    Raised when effects are removed from a contract that states none of that kind.
    """

    edit: RemoveEffect
    """
    The edit that found nothing to remove.
    """

    contract: Contract
    """
    The contract it was to be removed from.
    """

    def error_message(self) -> str:
        return (
            f"The contract states no {self.edit.effect_type.__name__} effect on a "
            f"{self.edit.fact_type.__name__}, only {self.contract.effects}."
        )

    def suggest_correction(self) -> str:
        return (
            "Name the kind of change and the kind of fact of an effect the action "
            "states."
        )
