"""
Exceptions raised when a plan is put together wrongly, as opposed to the failures of
:mod:`coraplex.plans.failures` a running plan can recover from.
"""

from __future__ import annotations

from dataclasses import dataclass

from typing_extensions import TYPE_CHECKING

from krrood.exceptions import DataclassException

if TYPE_CHECKING:
    from coraplex.plans.contracts import Contract, Effect

# %% editing contracts


@dataclass(kw_only=True)
class EffectNotInContract(DataclassException):
    """
    Raised when an effect is removed from a contract that does not state it.
    """

    effect: Effect
    """
    The effect that was to be removed.
    """

    contract: Contract
    """
    The contract it was to be removed from.
    """

    def error_message(self) -> str:
        return (
            f"The contract states no effect {self.effect}, only "
            f"{self.contract.effects}."
        )

    def suggest_correction(self) -> str:
        return (
            "Name the effect exactly as the action states it, with the same kind of "
            "change and an equal fact."
        )
