"""
Heights at which test objects stand on the surfaces of their worlds.
"""

from __future__ import annotations

from semantic_digital_twin.world_description.world_entity import Body

# %% standing on a surface


def resting_height(*, body: Body, surface: Body) -> float:
    """
    :param body: The body to stand up, upright in its world.
    :param surface: The body it stands on, which may belong to another world.
    :return: The height above the root of the world of `surface` at which the origin of
        `body` puts its bottom on the top of `surface`.
    """
    surface_top = (
        surface.collision.bounding_box_collection_in_frame(
            reference_frame=surface._world.root
        )
        .bounding_box()
        .to_array_bounds()
        .upper[2]
    )
    body_bottom = (
        body.collision.bounding_box_collection_in_frame(reference_frame=body)
        .bounding_box()
        .to_array_bounds()
        .lower[2]
    )
    return float(surface_top - body_bottom)
