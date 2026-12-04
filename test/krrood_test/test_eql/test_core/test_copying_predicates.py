"""
Tests for copying predicates, as a caller does to keep one that refers to other objects
than the original.
"""

from __future__ import annotations

from copy import copy, deepcopy

import pytest

from typing_extensions import Any, Callable

from ...dataset.value_comparisons import IsGreaterThan

# %% copies of a predicate


@pytest.mark.parametrize("copied_with", [copy, deepcopy], ids=["shallow", "deep"])
def test_a_copied_predicate_states_the_same_as_the_original(
    copied_with: Callable[[Any], Any],
) -> None:
    """
    A predicate is built through its constructor's arguments, which a copy has to pass
    on as well.
    """
    original = IsGreaterThan(value=2.0, bound=1.0)

    copied = copied_with(original)

    assert copied is not original
    assert copied == original
