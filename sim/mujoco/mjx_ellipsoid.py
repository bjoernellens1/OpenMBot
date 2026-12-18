"""One-point convex contacts for out-of-round balls on the MJX-JAX bench."""

from jax import numpy as jnp
from mujoco.mjx._src import collision_convex, collision_driver, math
from mujoco.mjx._src.collision_types import GeomInfo
from mujoco.mjx._src.types import GeomType


@collision_convex.collider(ncon=1)
def _ellipsoid_convex(ellipsoid, convex):
    # Map the solids into the ellipsoid's unit-sphere coordinates. Face normals
    # transform by the inverse transpose, unlike the face vertices.
    axes = ellipsoid.size
    relative = ellipsoid.mat.T @ convex.mat
    normals = (convex.face_normal @ relative.T) * axes
    normals /= jnp.linalg.norm(normals, axis=-1, keepdims=True)
    polygon = convex.replace(
        pos=(ellipsoid.mat.T @ (convex.pos - ellipsoid.pos)) / axes,
        mat=jnp.eye(3),
        face=convex.face @ (relative / axes[:, None]).T,
        face_normal=normals,
    )
    unit_sphere = GeomInfo(jnp.zeros(3), jnp.eye(3), jnp.ones(3))
    gap, position, normal = collision_convex._sphere_convex(unit_sphere, polygon)

    # Map the contact back to world coordinates. Rescale signed separation
    # along the world normal to first order at the contact.
    normal, scale = math.normalize_with_norm(ellipsoid.mat @ (normal / axes))
    return (
        gap / scale,
        ellipsoid.pos + ellipsoid.mat @ (position * axes),
        math.make_frame(normal),
    )


def register_ellipsoid_contacts():
    """Enable the missing pairs before loading an ellipsoid bench into MJX."""
    for other in (GeomType.BOX, GeomType.MESH):
        collision_driver._COLLISION_FUNC.setdefault((GeomType.ELLIPSOID, other), _ellipsoid_convex)
