from dataclasses import fields

import pytest

import giskardpy
from cramph.plotters.plot_specs import NodePlotSpec
from krrood.class_diagrams.utils import classes_of_package
from giskardpy.motion_statechart.tasks.collision_avoidance import (
    ExternalCollisionAvoidance,
    SelfCollisionAvoidance,
)
from cramph.node import CancelStatechart
from giskardpy.motion_statechart.graph_node import (
    EndMotion,
    Task,
)
from cramph.plotters.styles import (
    NodeDrawingStyle,
)

# %% plot specifications of motion nodes


def test_collision_avoidance_goals_collapse_their_children():
    assert ExternalCollisionAvoidance().plot_specifications.collapse_children
    assert SelfCollisionAvoidance().plot_specifications.collapse_children


def test_terminal_nodes_and_tasks_have_correct_plot_specifications():
    assert EndMotion().plot_specifications.extra_border_styles == ["rounded"]
    assert CancelStatechart(
        exception=Exception()
    ).plot_specifications.extra_border_styles == ["dashed, rounded"]
    assert Task().plot_specifications.style == NodeDrawingStyle.TASK.style
    assert Task().plot_specifications.shape == NodeDrawingStyle.TASK.shape


@pytest.mark.parametrize(
    "cancel_node_type",
    [
        node_type
        for node_type in classes_of_package(giskardpy)
        if isinstance(node_type, type) and issubclass(node_type, CancelStatechart)
    ],
)
def test_the_cancel_nodes_of_giskardpy_are_drawn_as_cancel_nodes(
    cancel_node_type: type[CancelStatechart],
) -> None:
    [plot_specifications] = [
        node_field
        for node_field in fields(cancel_node_type)
        if node_field.name == "plot_specifications"
    ]

    assert plot_specifications.default_factory == NodePlotSpec.create_cancel_style
