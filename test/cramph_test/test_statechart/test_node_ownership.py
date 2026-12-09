"""
Tests that every node has a framework that ticks it and every composite node a framework
that may change its children, and that a statechart lets only that framework change
them.
"""

from __future__ import annotations

import json
from dataclasses import dataclass

import pytest
from typing_extensions import Any, Self

from cramph.composites import (
    ChildChooserAccess,
    CompositeNodeChoosingItsChild,
    Sequence,
)
from cramph.context import StatechartContext
from cramph.data_types import Framework, ObservationStateValue
from cramph.exceptions import (
    ChildrenOwnedByAnotherFrameworkError,
    TerminalNodeTickedByAFrameworkError,
)
from cramph.node import (
    EndStatechart,
    ReadingFramework,
    StructureCopyCompositeNode,
    StructureCopyNode,
)
from cramph.nodes_for_testing import NodeSucceedingOnObservingTrue
from cramph.executor import StatechartExecutor
from cramph.statechart import Statechart
from krrood.adapters.json_serializer import from_json, to_json
from semantic_digital_twin.world import World

from .test_composite_node_choosing_its_child import ChooserAnsweringInTurn

# %% helpers


def through_json_string(*, document: dict[str, Any]) -> dict[str, Any]:
    """
    :return: `document` after a trip through a JSON string, as another process gets it.
    """
    return json.loads(json.dumps(document))


def statechart_of(*, framework: Framework | None) -> Statechart:
    """
    :return: An empty statechart that `framework` runs.
    """
    return Statechart(context=StatechartContext(world=World(), framework=framework))


def step(*, name: str) -> NodeSucceedingOnObservingTrue:
    """
    :return: A structure node, which succeeds once it observes True.
    """
    return NodeSucceedingOnObservingTrue(
        name=name, observation=ObservationStateValue.TRUE
    )


def read_by(*, statechart: Statechart, framework: Framework) -> Statechart:
    """
    :return: `statechart` as `framework` reads its whole document in another process.
    """
    return Statechart.from_json(
        data=through_json_string(document=statechart.to_json()),
        context=StatechartContext(world=World(), framework=framework),
        **ReadingFramework(reader=framework).create_kwargs(),
    )


def follow(*, statechart: Statechart, framework: Framework) -> Statechart:
    """
    :return: A statechart of `framework` that applied every change block of
        `statechart`.
    """
    follower = statechart_of(framework=framework)
    for block in statechart.structure_change_recorder.change_blocks:
        follower.apply_change_block_from_json(
            data=through_json_string(document=block.to_json()),
            **ReadingFramework(reader=framework).create_kwargs(),
        )
    return follower


def sequence_perception_ticks(
    *, structuring_framework: Framework | None = None
) -> Sequence:
    """
    :return: A sequence of two structure nodes that the perception framework ticks.
    """
    return Sequence(
        name="look around",
        nodes=[step(name="look left"), step(name="look right")],
        ticking_framework=Framework.ROBOKUDO,
        structuring_framework=structuring_framework,
    )


# %% who ticks a node


def test_a_structure_node_takes_the_ticking_framework_of_its_parent() -> None:
    """
    A node whose class names no framework is ticked where its parent is.
    """
    sequence = sequence_perception_ticks()
    statechart_of(framework=Framework.CORAPLEX).add_node(node=sequence)

    assert [child.ticking_framework for child in sequence.children] == [
        sequence.ticking_framework
    ] * 2


def test_a_node_below_a_node_another_framework_ticks_keeps_its_own_framework() -> None:
    """
    The framework a node names outranks the one of the parent.
    """
    reaching = NodeSucceedingOnObservingTrue(
        name="reach",
        observation=ObservationStateValue.TRUE,
        ticking_framework=Framework.GISKARDPY,
    )
    sequence = Sequence(
        name="look and reach",
        nodes=[step(name="look"), reaching],
        ticking_framework=Framework.ROBOKUDO,
    )
    statechart_of(framework=Framework.CORAPLEX).add_node(node=sequence)

    assert [child.ticking_framework for child in sequence.children] == [
        sequence.ticking_framework,
        reaching.ticking_framework,
    ]


def test_a_structure_node_below_a_node_another_framework_ticks_is_read_as_a_stand_in() -> (
    None
):
    """
    The reader ticks neither the node nor the structure nodes below it.
    """
    statechart = statechart_of(framework=Framework.CORAPLEX)
    statechart.add_node(node=sequence_perception_ticks())

    read = read_by(statechart=statechart, framework=Framework.GISKARDPY)

    assert [type(node) for node in read.nodes] == [
        StructureCopyCompositeNode,
        StructureCopyNode,
        StructureCopyNode,
    ]


def test_a_node_on_the_top_layer_is_ticked_by_the_framework_of_its_executor() -> None:
    statechart = statechart_of(framework=Framework.GISKARDPY)
    sequence = Sequence(nodes=[step(name="first"), step(name="second")])
    statechart.add_node(node=sequence)

    StatechartExecutor(context=statechart.context).compile(statechart=statechart)

    assert [node.ticking_framework for node in statechart.nodes] == [
        statechart.context.framework
    ] * 3


def test_a_node_joining_the_top_layer_after_the_compile_is_ticked_by_the_executor() -> (
    None
):
    statechart = statechart_of(framework=Framework.GISKARDPY)
    statechart.add_node(node=step(name="first"))
    StatechartExecutor(context=statechart.context).compile(statechart=statechart)

    joining = step(name="joining")
    statechart.add_node(node=joining)

    assert joining.ticking_framework == statechart.context.framework


def test_a_terminal_node_is_ticked_by_every_framework() -> None:
    statechart = statechart_of(framework=Framework.GISKARDPY)
    end = EndStatechart(name="end")
    statechart.add_nodes(nodes=[step(name="first"), end])

    StatechartExecutor(context=statechart.context).compile(statechart=statechart)

    assert end.ticking_framework is None


def test_a_statechart_executed_in_a_context_naming_no_framework_names_none() -> None:
    """
    Every node of it runs in the one process.
    """
    statechart = statechart_of(framework=None)
    statechart.add_node(node=Sequence(nodes=[step(name="first")]))

    StatechartExecutor(context=statechart.context).compile(statechart=statechart)

    assert [node.ticking_framework for node in statechart.nodes] == [None, None]


def test_a_terminal_node_naming_a_ticking_framework_is_refused() -> None:
    """
    Every framework ends its statechart through the terminal nodes, so they name none.
    """
    with pytest.raises(TerminalNodeTickedByAFrameworkError):
        EndStatechart(name="end", ticking_framework=Framework.ROBOKUDO)


# %% who may change the children of a composite node


def test_a_composite_node_naming_no_structuring_framework_is_owned_by_its_ticking_framework() -> (
    None
):
    """
    The framework that ticks a composite node may change its children.
    """
    sequence = sequence_perception_ticks()

    assert sequence.structure_owner == sequence.ticking_framework


def test_a_composite_node_naming_a_structuring_framework_is_owned_by_it() -> None:
    """
    The framework holding what a choice is made from may change the children of a node
    another framework ticks.
    """
    sequence = sequence_perception_ticks(structuring_framework=Framework.CORAPLEX)

    assert sequence.structure_owner == Framework.CORAPLEX


def test_the_structure_owner_survives_a_trip_through_json() -> None:
    """
    A framework reading the node knows who may change its children.
    """
    sequence = sequence_perception_ticks(structuring_framework=Framework.CORAPLEX)
    statechart_of(framework=Framework.CORAPLEX).add_node(node=sequence)

    read = from_json(
        through_json_string(document=to_json(sequence)),
        **ReadingFramework(reader=Framework.ROBOKUDO).create_kwargs(),
    )

    assert read.structure_owner == sequence.structure_owner


@pytest.mark.parametrize("ticking_framework", [None, Framework.ROBOKUDO])
def test_a_structure_copy_keeps_the_structure_owner(
    ticking_framework: Framework | None,
) -> None:
    """
    The copy names the framework that may change the children of the node it copies.
    """
    sequence = Sequence(
        name="steps",
        nodes=[step(name="first")],
        ticking_framework=ticking_framework,
        structuring_framework=Framework.CORAPLEX,
    )
    statechart = statechart_of(framework=Framework.CORAPLEX)
    statechart.add_node(node=sequence)

    copy = statechart.create_structure_copy().get_node_by_index(index=sequence.index)

    assert copy.structure_owner == sequence.structure_owner


def test_a_framework_may_not_change_the_children_of_a_node_another_framework_owns() -> (
    None
):
    """
    The motion framework cannot add a step to a sequence the perception framework ticks.
    """
    sequence = sequence_perception_ticks()
    statechart = statechart_of(framework=Framework.GISKARDPY)
    statechart.add_node(node=sequence)

    with pytest.raises(ChildrenOwnedByAnotherFrameworkError):
        sequence.add_node(node=step(name="look up"))


def test_a_refused_change_of_children_leaves_the_statechart_usable() -> None:
    """
    The change is refused before anything changed, so the statechart is not broken.
    """
    sequence = sequence_perception_ticks()
    statechart = statechart_of(framework=Framework.GISKARDPY)
    statechart.add_node(node=sequence)

    with pytest.raises(ChildrenOwnedByAnotherFrameworkError):
        sequence.add_node(node=step(name="look up"))

    statechart.check_not_broken()
    assert [child.name for child in sequence.children] == ["look left", "look right"]


def test_the_owning_framework_may_change_the_children() -> None:
    """
    The perception framework adds a step to a sequence it ticks.
    """
    sequence = sequence_perception_ticks()
    statechart = statechart_of(framework=Framework.ROBOKUDO)
    statechart.add_node(node=sequence)

    sequence.add_node(node=(looking_up := step(name="look up")))

    assert sequence.children[-1] is looking_up


def test_a_refused_removal_leaves_the_statechart_usable() -> None:
    """
    The motion framework cannot remove a step of a sequence the perception framework
    ticks, and the statechart stays as it was.
    """
    sequence = sequence_perception_ticks()
    statechart = statechart_of(framework=Framework.GISKARDPY)
    statechart.add_node(node=sequence)

    with pytest.raises(ChildrenOwnedByAnotherFrameworkError):
        statechart.remove_node(node=sequence.children[1])

    statechart.check_not_broken()
    assert [child.name for child in sequence.children] == ["look left", "look right"]


def test_a_refused_replacement_leaves_the_statechart_usable() -> None:
    """
    The motion framework cannot replace a step of a sequence the perception framework
    ticks, and the statechart stays as it was.
    """
    sequence = sequence_perception_ticks()
    statechart = statechart_of(framework=Framework.GISKARDPY)
    statechart.add_node(node=sequence)

    with pytest.raises(ChildrenOwnedByAnotherFrameworkError):
        statechart.replace(node=sequence.children[0], replacement=step(name="look up"))

    statechart.check_not_broken()
    assert [child.name for child in sequence.children] == ["look left", "look right"]


def test_any_framework_may_change_the_children_of_a_node_no_framework_owns() -> None:
    """
    A node naming no framework is changed as before.
    """
    sequence = Sequence(name="steps", nodes=[step(name="first")])
    statechart = statechart_of(framework=Framework.GISKARDPY)
    statechart.add_node(node=sequence)

    sequence.add_node(node=(second := step(name="second")))

    assert sequence.children[-1] is second


def test_a_statechart_naming_no_framework_may_change_the_children_of_every_node() -> (
    None
):
    """
    A statechart that runs every node in its own process changes them as before.
    """
    sequence = sequence_perception_ticks()
    statechart = statechart_of(framework=None)
    statechart.add_node(node=sequence)

    sequence.add_node(node=(looking_up := step(name="look up")))

    assert sequence.children[-1] is looking_up


def test_a_framework_adds_a_node_another_framework_owns_with_its_children() -> None:
    """
    The framework sending a statechart builds every node in it, including the children a
    node takes while it joins.
    """
    sequence = sequence_perception_ticks()

    statechart_of(framework=Framework.CORAPLEX).add_node(node=sequence)

    assert [child.name for child in sequence.children] == ["look left", "look right"]


def test_a_framework_follows_the_change_of_children_the_owner_made() -> None:
    """
    A framework that does not own a node takes over the changes its owner made to it.
    """
    owner = statechart_of(framework=Framework.ROBOKUDO)
    owner.add_node(node=(sequence := sequence_perception_ticks()))
    sequence.add_node(node=step(name="look up"))

    follower = follow(statechart=owner, framework=Framework.GISKARDPY)

    assert [child.name for child in follower.nodes[0].children] == [
        "look left",
        "look right",
        "look up",
    ]


def test_a_framework_adds_the_nodes_the_owner_wrote_below_its_node() -> None:
    """
    Nodes the owner added below a node it ticks reach a framework that read the
    statechart before.
    """
    owner = statechart_of(framework=Framework.ROBOKUDO)
    owner.add_node(node=(sequence := sequence_perception_ticks()))
    reader = read_by(statechart=owner, framework=Framework.GISKARDPY)
    first_new_index = len(owner.nodes)
    sequence.add_node(node=step(name="look up"))

    reader.add_nodes_from_json(
        data=through_json_string(
            document=owner.nodes_from_to_json(first_node_index=first_new_index)
        ),
        **ReadingFramework(reader=Framework.GISKARDPY).create_kwargs(),
    )

    assert [child.name for child in reader.nodes[0].children] == [
        child.name for child in sequence.children
    ]


def test_a_framework_follows_the_owner_removing_a_child_and_its_parent() -> None:
    """
    The owner removes a step and then its sequence in one block, which holds no change
    of the children of the sequence.
    """
    owner = statechart_of(framework=Framework.ROBOKUDO)
    owner.add_node(node=(sequence := sequence_perception_ticks()))
    with owner.modify():
        owner.remove_node(node=sequence.children[1])
        owner.remove_node(node=sequence)

    assert follow(statechart=owner, framework=Framework.GISKARDPY).nodes == []


# %% who chooses the child of a node during a tick


@pytest.mark.parametrize("has_child_left", [True, False])
def test_a_tick_leaves_the_choice_to_the_structure_owner(has_child_left: bool) -> None:
    """
    Another framework neither chooses a child nor gives up on choosing; it waits for the
    change of the owner.
    """
    context = StatechartContext(world=World(), framework=Framework.GISKARDPY)
    context.add_extension(
        extension=ChildChooserAccess(
            choosers=[
                ChooserAnsweringInTurn(
                    children=[step(name="chosen")] if has_child_left else []
                )
            ]
        )
    )
    statechart = Statechart(context=context)
    choosing_node = CompositeNodeChoosingItsChild(
        name="choose", structuring_framework=Framework.CORAPLEX
    )
    statechart.add_node(node=choosing_node)
    executor = StatechartExecutor(context=context)
    executor.compile(statechart=statechart)

    for _ in range(3):
        executor.tick()

    assert choosing_node.is_waiting_for_a_child


def test_a_framework_that_does_not_own_the_children_cannot_give_up() -> None:
    context = StatechartContext(world=World(), framework=Framework.GISKARDPY)
    statechart = Statechart(context=context)
    choosing_node = CompositeNodeChoosingItsChild(
        name="choose", structuring_framework=Framework.CORAPLEX
    )
    context.add_extension(extension=ChildChooserAccess(choosers=[]))
    statechart.add_node(node=choosing_node)

    with pytest.raises(ChildrenOwnedByAnotherFrameworkError):
        choosing_node.give_up()


# %% choosing on a copy that another framework ticks


@dataclass(kw_only=True)
class NodesOfTwoFrameworksWaiting:
    """
    A node coraplex owns and a node giskardpy owns, both waiting for a child in a
    statechart that names no framework.
    """

    owned_by_coraplex: CompositeNodeChoosingItsChild
    """
    The node whose children coraplex chooses.
    """

    owned_by_giskardpy: CompositeNodeChoosingItsChild
    """
    The node whose children giskardpy chooses.
    """

    @classmethod
    def asking(cls, *, chooser: ChooserAnsweringInTurn) -> Self:
        """
        :param chooser: Answers only once both nodes wait for a child.
        """
        context = StatechartContext(world=World())
        context.add_extension(extension=ChildChooserAccess(choosers=[chooser]))
        statechart = Statechart(context=context)
        waiting = cls(
            owned_by_coraplex=CompositeNodeChoosingItsChild(
                name="coraplex's", structuring_framework=Framework.CORAPLEX
            ),
            owned_by_giskardpy=CompositeNodeChoosingItsChild(
                name="giskardpy's", structuring_framework=Framework.GISKARDPY
            ),
        )
        statechart.add_nodes(
            nodes=[waiting.owned_by_coraplex, waiting.owned_by_giskardpy]
        )
        # A count below zero never reaches zero, so the nodes wait while it compiles.
        chooser.unanswered_questions = -1
        StatechartExecutor(context=context).compile(statechart=statechart)
        chooser.unanswered_questions = 0
        return waiting


def test_a_framework_chooses_the_children_only_of_the_nodes_it_owns() -> None:
    chooser = ChooserAnsweringInTurn(children=[step(name="chosen")])
    waiting = NodesOfTwoFrameworksWaiting.asking(chooser=chooser)

    waiting.owned_by_coraplex.statechart.choose_children_for_waiting_nodes(
        structure_owner=Framework.CORAPLEX
    )

    assert [child.name for child in waiting.owned_by_coraplex.chosen_children] == [
        "chosen"
    ]
    assert waiting.owned_by_giskardpy.is_waiting_for_a_child


def test_the_nodes_waiting_for_a_child_are_those_of_their_structure_owner() -> None:
    waiting = NodesOfTwoFrameworksWaiting.asking(
        chooser=ChooserAnsweringInTurn(children=[])
    )

    waiting_nodes = waiting.owned_by_coraplex.statechart.nodes_waiting_for_a_child(
        structure_owner=Framework.CORAPLEX
    )

    assert waiting_nodes == [waiting.owned_by_coraplex]


def test_a_node_choosing_its_child_that_joins_with_a_choice_is_owned_by_the_chooser() -> (
    None
):
    """
    Its children are chosen where the choice that added it was made.
    """
    joining = CompositeNodeChoosingItsChild(name="joining")
    waiting = NodesOfTwoFrameworksWaiting.asking(
        chooser=ChooserAnsweringInTurn(children=[Sequence(nodes=[joining])])
    )

    waiting.owned_by_coraplex.statechart.choose_children_for_waiting_nodes(
        structure_owner=Framework.CORAPLEX
    )

    assert joining.structure_owner == Framework.CORAPLEX


def test_claiming_the_nodes_choosing_their_child_owns_their_children() -> None:
    """
    The claim outranks the framework that ticks them, which owns them otherwise.
    """
    statechart = statechart_of(framework=None)
    statechart.context.add_extension(extension=ChildChooserAccess(choosers=[]))
    unclaimed = CompositeNodeChoosingItsChild(
        name="unclaimed", ticking_framework=Framework.GISKARDPY
    )
    claimed = CompositeNodeChoosingItsChild(
        name="claimed", structuring_framework=Framework.CORAPLEX
    )
    statechart.add_nodes(nodes=[unclaimed, claimed])

    statechart.claim_choosing_nodes(framework=Framework.CORAPLEX)

    assert [unclaimed.structure_owner, claimed.structure_owner] == [
        Framework.CORAPLEX
    ] * 2


def test_claiming_a_node_choosing_its_child_another_framework_structures_is_refused() -> (
    None
):
    statechart = statechart_of(framework=None)
    statechart.context.add_extension(extension=ChildChooserAccess(choosers=[]))
    statechart.add_node(
        node=CompositeNodeChoosingItsChild(
            name="owned", structuring_framework=Framework.GISKARDPY
        )
    )

    with pytest.raises(ChildrenOwnedByAnotherFrameworkError):
        statechart.claim_choosing_nodes(framework=Framework.CORAPLEX)
