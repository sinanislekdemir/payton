"""Camera module"""

import logging
import math
from typing import Any

import numpy as np

from payton.math.functions import add_vectors, sub_vector, vector_transform_4
from payton.math.geometry import raycast_plane_intersect
from payton.math.matrix import (
    apply_matrix_to_vector,
    create_look_at,
    create_orthogonal_projection_matrix,
    create_perspective_projection,
    matrix_inverse,
)
from payton.math.vector import Vector3D, normalize_vector_np
from payton.scene.geometry.base import Object

logger = logging.getLogger(__name__)

BUTTON_LEFT = 1
BUTTON_RIGHT = 2
BUTTON_MIDDLE = 3

__all__ = ["BUTTON_LEFT", "BUTTON_MIDDLE", "BUTTON_RIGHT", "Camera", "Camera2D"]


class Camera:
    def __init__(
        self,
        position: Vector3D | None = None,
        target: Vector3D | None = None,
        up: Vector3D | None = None,
        target_object: Object | None = None,
        fov: float = 45.0,
        aspect_ratio: float = 1.33333,
        near: float = 0.1,
        far: float = 100.0,
        zoom: float = 10.0,
        active: bool = False,
        perspective: bool = True,
        viewport_size: Vector3D | None = None,
        **kwargs: Any,
    ) -> None:
        """Initialize the camera

        Keyword arguments:
        position -- Position of the camera in space
        target -- Where does the camera point?
        up -- Up direction of the camera (roll)
        target_object -- Camera will follow the target object if defined
        fov -- Field of view in degrees
        aspect_ratio -- Aspect ratio of the camera
        near -- Nearest distance that the camera can see
        far -- Furthest distance that the camera can see (effects performance)
        zoom -- Zoom ratio
        active -- Is this the active camera in the scene?
        perspective -- Perspective camera if True, otherwise Orthographic camera (default True)
        """
        self.position = [10.0, 10.0, 5.0] if position is None else position
        self.target = [0.0, 0.0, 0.0] if target is None else target
        self.up = [0.0, 0.0, 1.0] if up is None else up

        self.target_object: Object | None = target_object
        self._previous_target_location: Vector3D | None = None
        self.fov: float = fov
        self.aspect_ratio: float = aspect_ratio
        self._near: float = near
        self._far: float = far
        self.min_elevation = -1
        self.max_elevation = -1
        self.min_distance = 0
        self.max_distance = -1

        # zoom factor for Orthographic projection
        self._zoom: float = zoom
        self.active: bool = active
        self._perspective: bool = perspective
        self._use_cache = False
        self._viewport_size = [0.0, 0.0]
        if viewport_size:
            self._viewport_size = viewport_size

        # Store matrices for future reference.
        self._projection: np.ndarray | None = None
        self._view: np.ndarray | None = None
        self._prev_intersection: np.ndarray | None = None

    def to_dict(self) -> dict[str, Any]:
        """Convert the camera to a dictionary"""
        return {
            "position": self.position,
            "target": self.target,
            "up": self.up,
            "fov": self.fov,
            "aspect_ratio": self.aspect_ratio,
            "zoom": self._zoom,
            "near": self._near,
            "far": self._far,
            "perspective": self.perspective,
        }

    def distance(self) -> float:
        """Calculate distance to target and return as a float"""
        xdiff = self.position[0] - self.target[0]
        ydiff = self.position[1] - self.target[1]
        zdiff = self.position[2] - self.target[2]
        res = math.sqrt(xdiff * xdiff + ydiff * ydiff + zdiff * zdiff)
        if res == 0:
            res = 0.001
        return res

    @property
    def perspective(self) -> bool:
        """Is this a perspective projected camera"""
        return self._perspective

    @perspective.setter
    def perspective(self, perspective: bool) -> None:
        """Set perspective

        Keyword arguments:
        perspective -- Boolean (True for perspective, False for orthographic)
        """
        self._perspective = perspective
        self._use_cache = False

    @property
    def zoom(self) -> float:
        """Return the zoom factor as a float"""
        return self._zoom

    @zoom.setter
    def zoom(self, zoom_ratio: float) -> None:
        """Set the zoom factor

        Keyword arguments:
        zoom_ratio -- Zoom ratio to be set
        """
        self._zoom = zoom_ratio
        self._use_cache = False

    @property
    def near(self) -> float:
        """Return the near plane distance"""
        return self._near

    @near.setter
    def near(self, distance: float) -> None:
        """Set the near plane distance

        Keyword arguments:
        distance -- Distance in units
        """
        self._near = distance
        self._use_cache = False

    @property
    def far(self) -> float:
        """Return the far plane distance"""
        return self._far

    @far.setter
    def far(self, distance: float) -> None:
        """Set the far plane distance

        Keyword arguments:
        distance -- Distance in units
        """
        self._far = distance
        self._use_cache = False

    def rotate_around_target(self, phi: float, theta: float) -> None:
        """Rotate the camera around the target.

        NOTE: This method works with Spherical Coordinates!
        https://en.wikipedia.org/wiki/Spherical_coordinate_system
        Keyword arguments:
        phi -- Phi angle in radians
        theta -- Theta angle in radians"""

        diff = sub_vector(self.position, self.target)

        r = self.distance()
        current_theta = math.acos(diff[2] / r)
        current_phi = math.atan2(diff[1], diff[0])

        if self.min_elevation != -1 and current_theta < self.min_elevation:
            current_theta = self.min_elevation

        if self.max_elevation != -1 and current_theta > self.max_elevation:
            current_theta = self.max_elevation

        ct = current_theta + math.radians(theta)
        cp = current_phi + math.radians(phi)
        ct = max(ct, 0.001)
        ct = min(ct, 3.13)

        x = r * math.sin(ct) * math.cos(cp)
        y = r * math.sin(ct) * math.sin(cp)
        z = r * math.cos(ct)

        self.position = [
            x + self.target[0],
            y + self.target[1],
            z + self.target[2],
        ]
        self._use_cache = False

    def pan(self, x: int, y: int, w: int, h: int) -> None:
        """Pan the camera to sideways

        Keyword arguments:
        x -- X displacement
        y -- Y displacement
        w -- Width of the viewport
        h -- Height of the viewport
        """
        if self.target_object is not None:
            logger.error("Camera has an active target, can not pan")
            return
        px = math.ceil(w / 2)
        py = math.ceil(h / 2)
        _ceye, center_vector = self.screen_to_world(px, py, w, h)
        eye, vector = self.screen_to_world(x, y, w, h)
        starget = self.target
        hit = raycast_plane_intersect(eye, vector, starget, center_vector)
        if hit is None:
            return
        if self._prev_intersection is None:
            self._prev_intersection = hit
        else:
            diff = np.subtract(self._prev_intersection, hit)
            self.position = [
                self.position[0] + diff[0],
                self.position[1] + diff[1],
                self.position[2] + diff[2],
            ]
            self.target = [
                self.target[0] + diff[0],
                self.target[1] + diff[1],
                self.target[2] + diff[2],
            ]
        self._use_cache = False

    def mouse_move(
        self,
        button: int,
        shift: bool,
        ctrl: bool,
        x: int,
        y: int,
        xrel: int,
        yrel: int,
        w: int,
        h: int,
    ) -> None:
        """Mouse move event handler for rotation and panning

        Keyword arguments:
        button -- Pressed button
        shift -- If the shift key is down
        ctrl -- If the ctrl key is down
        x -- x coordinate of the cursor
        y -- y coordinate of the cursor
        xrel -- x displacement of the cursor
        yrel -- y displacement of the cursor
        w -- Viewport width
        h -- Viewport height
        """
        if button == BUTTON_RIGHT:
            self.rotate_around_target(-xrel, -yrel)

        if button == BUTTON_MIDDLE:
            self.pan(x, y, w, h)

    def mouse_wheel(self, yrel: int) -> None:
        """Mouse wheel event handler for zoom

        Keyword arguments:
        yrel -- y displacement of the cursor
        """
        if self.perspective:
            self.distance_to_target(self.distance() + yrel)
        else:
            self.distance_to_target(self.zoom + yrel)

    def distance_to_target(self, distance: float) -> None:
        """Set the distance to the target

        NOTE: This refers to the radius in spherical coordinates

        Keyword arguments:
        distance -- Distance to target
        """
        if not self.perspective:
            self.zoom = distance
            return

        if self.max_distance != -1:
            distance = min(distance, self.max_distance)
        distance = max(distance, self.min_distance)

        diff = sub_vector(self.position, self.target)
        _theta = math.acos(diff[2] / self.distance())
        _phi = math.atan2(diff[1], diff[0])

        self.position = [
            self.target[0] + distance * math.sin(_theta) * math.cos(_phi),
            self.target[1] + distance * math.sin(_theta) * math.sin(_phi),
            self.target[2] + distance * math.cos(_theta),
        ]
        self._use_cache = False

    def render(self) -> tuple[np.ndarray, np.ndarray]:
        """Render the camera."""
        if (
            self._use_cache
            and self.target_object is None
            and self._projection is not None
            and self._view is not None
        ):
            return self._projection, self._view

        if self.perspective:
            proj_matrix = create_perspective_projection(
                self.fov,
                self.aspect_ratio,
                self.near,
                self.far,
                dtype=np.float32,
            )
        else:
            x = 70 * (self.aspect_ratio)
            y = 70
            if self.zoom == 0:
                self.zoom = 0.01
            self.near = max(self.near, 1)
            proj_matrix = create_orthogonal_projection_matrix(
                left=(-x / self.zoom),
                right=(x / self.zoom),
                top=(y / self.zoom),
                bottom=(-y / self.zoom),
                near=self.near,
                far=self.far,
                dtype=np.float32,
            )

        self._projection = proj_matrix
        eye = np.array(list(self.position), dtype=np.float32)
        eye = self._apply_target_following(eye)

        target = np.array(list(self.target), dtype=np.float32)
        up = np.array(list(self.up), dtype=np.float32)
        view_matrix = create_look_at(eye[:3], target[:3], up[:3])
        self._view = view_matrix
        self._use_cache = True
        return proj_matrix, view_matrix

    def _apply_target_following(self, eye: np.ndarray) -> np.ndarray:
        """Move the camera to follow :attr:`target_object`, if defined.

        This is called from :meth:`render` right before the view matrix is
        built. Subclasses (e.g. :class:`Camera2D`) can override it to change
        how the camera tracks a target.

        Parameters
        ----------
        eye : numpy.ndarray
            The current camera eye position.

        Returns
        -------
        numpy.ndarray
            The (possibly updated) camera eye position.
        """
        if self.target_object:
            # I believe there is a bug at mypy about @property methods
            if self._previous_target_location is None:
                self._previous_target_location = self.target_object.position
            target_diff = sub_vector(
                self.target_object.position, self._previous_target_location
            )
            self.position = add_vectors(self.position, target_diff)
            eye = np.array(list(self.position), dtype=np.float32)
            self.target = self.target_object.position
            self._previous_target_location = self.target_object.position
        return eye

    def world_to_screen(self, world_coordinates: Vector3D) -> Vector3D:
        """Turn the world coordinates into screen coordinates.

        Keyword arguments:
        world_coordinates -- 3D Vector in space coordinates

        Returns:
        3D vector coordinates.
        """
        if len(world_coordinates) == 3:
            world_coordinates.append(1)
        proj_matrix, view_matrix = self.render()
        clip_space = vector_transform_4(world_coordinates, view_matrix.tolist())
        clip_space = vector_transform_4(clip_space, proj_matrix.tolist())
        div = clip_space[3]
        clip_space = [elem / div for elem in clip_space]
        clip_space = [
            self._viewport_size[0] * (clip_space[0] + 1) / 2.0,
            self._viewport_size[1]
            - (self._viewport_size[1] * (clip_space[1] + 1) / 2.0),
            0,
        ]
        return clip_space

    def screen_to_world(
        self, x: int, y: int, width: int, height: int
    ) -> tuple[np.ndarray, np.ndarray]:
        """Turn the screen coordinates into world coordinates.

        Imagine a point on the surface of the camera (your cursor),
        this method turns X-Y coordinates into world coordinates

        Keyword arguments:
        x -- x coordinate of the cursor
        y -- y coordinate of the cursor
        width -- Width of the viewport
        height -- Height of the viewport
        """
        x_f = (2.0 * x) / width - 1.0
        y_f = 1.0 - (2.0 * y) / height

        eye = np.array(
            [self.position[0], self.position[1], self.position[2], 1.0],
            dtype=np.float32,
        )

        ray_start = np.array([x_f, y_f, 1.0, 1.0], dtype=np.float32)
        proj = self._projection
        assert proj is not None
        inv_proj = matrix_inverse(proj)
        eye_coords_ray = apply_matrix_to_vector(inv_proj, ray_start)
        eye_coords = np.array(
            [eye_coords_ray[0], eye_coords_ray[1], -1.0, 0.0], dtype=np.float32
        )
        view = self._view
        assert view is not None
        inv_view = matrix_inverse(view)
        ray_end = apply_matrix_to_vector(inv_view, eye_coords)

        if not self.perspective:
            ray_start = np.array([x_f, y_f, 1.0, 1.0], dtype=np.float32)
            eye_coords_ray = apply_matrix_to_vector(inv_proj, ray_start)
            eye_coords = np.array(
                [eye_coords_ray[0], eye_coords_ray[1], 0.0, 0.0],
                dtype=np.float32,
            )
            eye = apply_matrix_to_vector(inv_view, eye_coords)
            ray = ray_end - eye
            ray_dir = normalize_vector_np(ray[0:4])
            eye[0] -= ray_dir[0] * 500
            eye[1] -= ray_dir[1] * 500
            eye[2] -= ray_dir[2] * 500
            eye[3] = 1

            return eye, ray_dir

        ray_dir = normalize_vector_np(ray_end[0:4])
        return (eye, ray_dir)


class Camera2D(Camera):
    """A side-view camera locked to the X-Z plane.

    The camera always looks from negative Y towards +Y with +Z pointing up,
    so the X-Z plane is the visible "scene" plane. X is the screen
    horizontal, Z is the screen vertical. This is a natural fit for
    platformers, graph drawing and 2-D animation.

    The projection is always orthographic; :attr:`perspective` is forced to
    ``False`` and can not be changed. Rotation is disabled to keep the axis
    lock. Panning and zooming behave like the base :class:`Camera`.

    Keyword arguments:
    position -- Camera position. Defaults to ``[0, -depth, 0]``.
    target -- Where the camera points. Defaults to ``[position[0], 0, position[2]]``.
    up -- Up direction of the camera. Defaults to ``[0, 0, 1]``.
    target_object -- Camera follows this object along X-Z if defined.
    depth -- Fixed distance (signed, negative) of the camera on the Y axis.
    zoom -- Orthographic zoom ratio.
    near -- Nearest visible distance.
    far -- Furthest visible distance.
    aspect_ratio -- Aspect ratio of the camera.
    active -- Is this the active camera in the scene?
    viewport_size -- Size of the viewport in pixels.
    """

    def __init__(
        self,
        position: Vector3D | None = None,
        target: Vector3D | None = None,
        up: Vector3D | None = None,
        target_object: Object | None = None,
        depth: float = 10.0,
        zoom: float = 10.0,
        near: float = 1.0,
        far: float = 100.0,
        aspect_ratio: float = 1.33333,
        active: bool = False,
        viewport_size: Vector3D | None = None,
        **kwargs: Any,
    ) -> None:
        self._depth: float = -abs(depth)
        if position is None:
            position = [0.0, self._depth, 0.0]
        if target is None:
            target = [position[0], 0.0, position[2]]
        if up is None:
            up = [0.0, 0.0, 1.0]
        super().__init__(
            position=position,
            target=target,
            up=up,
            target_object=target_object,
            zoom=zoom,
            near=near,
            far=far,
            aspect_ratio=aspect_ratio,
            active=active,
            perspective=False,
            viewport_size=viewport_size,
            **kwargs,
        )

    @property
    def depth(self) -> float:
        """Signed distance of the camera on the Y axis (always negative)."""
        return self._depth

    @depth.setter
    def depth(self, depth: float) -> None:
        """Set the camera depth (distance from the X-Z plane).

        Keyword arguments:
        depth -- Distance in units. Only the magnitude is used; the camera
            is always kept in front of the scene, at negative Y.
        """
        self._depth = -abs(depth)
        self.position = [self.position[0], self._depth, self.position[2]]
        self._use_cache = False

    @property
    def perspective(self) -> bool:
        """Always ``False``; 2-D cameras are locked to orthographic."""
        return False

    @perspective.setter
    def perspective(self, perspective: bool) -> None:
        """Ignore attempts to enable perspective projection.

        Keyword arguments:
        perspective -- Ignored. A warning is logged if ``True`` is given.
        """
        if perspective:
            logger.debug("Camera2D is locked to orthographic projection")
        self._perspective = False
        self._use_cache = False

    @property
    def zoom(self) -> float:
        """Return the zoom factor as a float."""
        return self._zoom

    @zoom.setter
    def zoom(self, zoom_ratio: float) -> None:
        """Set the zoom factor, clamped to a small positive minimum.

        Keyword arguments:
        zoom_ratio -- Zoom ratio to be set
        """
        self._zoom = max(zoom_ratio, 0.01)
        self._use_cache = False

    def rotate_around_target(self, phi: float, theta: float) -> None:
        """Rotation is disabled for 2-D cameras to keep the X-Z axis lock.

        Keyword arguments:
        phi -- Ignored
        theta -- Ignored
        """
        logger.debug("Camera2D rotation is disabled")

    def _apply_target_following(self, eye: np.ndarray) -> np.ndarray:
        """Track :attr:`target_object` along the X-Z plane.

        Unlike the base camera, the depth (Y) stays fixed and the camera
        X/Z is snapped to the target object's X/Z, so the view direction is
        always +Y.

        Parameters
        ----------
        eye : numpy.ndarray
            The current camera eye position.

        Returns
        -------
        numpy.ndarray
            The updated camera eye position.
        """
        if self.target_object is not None:
            target_x = self.target_object.position[0]
            target_z = self.target_object.position[2]
            self.position = [target_x, self._depth, target_z]
            self.target = [target_x, 0.0, target_z]
            eye = np.array(list(self.position), dtype=np.float32)
        return eye
