"""Deterministic 2D/3D proximity-operations scene and raycasting helpers.

Coordinate frame:
    * Origin ``(0, 0, 0)`` sits at the sensor rig center.
    * ``+x`` points straight ahead (angle ``0`` rad).
    * ``+y`` points left (angle ``+pi/2`` rad).
    * ``-y`` points right (angle ``-pi/2`` rad).
    * ``+z`` points up.

Obstacle motion is a pure function of message time ``t_s`` so scenarios and
replays remain bit-identical across runs.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Literal

ObstacleShape = Literal["box", "cylinder"]


def _ping_pong(p0: float, v: float, lo: float, hi: float, t_s: float) -> tuple[float, float]:
    """Return ``(position, velocity)`` bouncing elastically inside ``[lo, hi]``."""
    span = hi - lo
    if v == 0.0 or span <= 0.0:
        return min(max(p0, lo), hi), 0.0
    p0_clamped = min(max(p0, lo), hi)
    raw = (p0_clamped - lo) + v * t_s
    period = 2.0 * span
    phase = raw % period
    if phase <= span:
        return lo + phase, v
    return hi - (phase - span), -v


@dataclass(frozen=True)
class Obstacle:
    """Static or moving box/cylinder obstacle with multi-modal surface properties.

    Attributes:
        id: Unique obstacle identifier.
        shape: ``"box"`` or ``"cylinder"``.
        pos: Initial center ``(x, y, z)`` in metres.
        size: For ``"box"``, full extents ``(dx, dy, dz)`` in metres.
            For ``"cylinder"``, ``(radius_x, radius_y, height)`` in metres
            (radius is taken as ``size[0]``).
        yaw_rad: Rotation around ``+z`` for boxes (radians).
        velocity: Constant or bouncing velocity ``(vx, vy, vz)`` in m/s.
        motion_bounds: Optional ``((x_min, x_max), (y_min, y_max))`` ping-pong
            bounds keeping a moving target inside the arena over long runs.
        lidar_reflectivity: ``0..1`` optical reflectivity (low causes dropouts).
        acoustic_reflectivity: ``0..1`` hardness for ultrasonic multipath ghosts.
        emissivity: ``0..1`` IR emissivity (bare metal ~0.15, Kapton tape ~0.85+).
        temp_c: True surface temperature in degrees Celsius.
        label: Human-readable description for Mission Control.
    """

    id: str
    shape: ObstacleShape
    pos: tuple[float, float, float]
    size: tuple[float, float, float]
    yaw_rad: float = 0.0
    velocity: tuple[float, float, float] = (0.0, 0.0, 0.0)
    motion_bounds: tuple[tuple[float, float], tuple[float, float]] | None = None
    lidar_reflectivity: float = 0.85
    acoustic_reflectivity: float = 0.90
    emissivity: float = 0.90
    temp_c: float = 24.0
    label: str = ""

    @property
    def is_moving(self) -> bool:
        """Return True if the obstacle has non-zero velocity."""
        return any(abs(c) > 1e-9 for c in self.velocity)

    def center_at(self, t_s: float) -> tuple[float, float, float]:
        """Return obstacle center ``(x, y, z)`` at message time ``t_s``."""
        vx, vy, vz = self.velocity
        px, py, pz = self.pos
        if self.motion_bounds is not None:
            (x_lo, x_hi), (y_lo, y_hi) = self.motion_bounds
            x, _ = _ping_pong(px, vx, x_lo, x_hi, t_s)
            y, _ = _ping_pong(py, vy, y_lo, y_hi, t_s)
        else:
            x = px + vx * t_s
            y = py + vy * t_s
        z = pz + vz * t_s
        return (x, y, z)

    def velocity_at(self, t_s: float) -> tuple[float, float, float]:
        """Return obstacle velocity ``(vx, vy, vz)`` at message time ``t_s``."""
        vx, vy, vz = self.velocity
        px, py, _ = self.pos
        if self.motion_bounds is not None:
            (x_lo, x_hi), (y_lo, y_hi) = self.motion_bounds
            _, vx = _ping_pong(px, vx, x_lo, x_hi, t_s)
            _, vy = _ping_pong(py, vy, y_lo, y_hi, t_s)
        return (vx, vy, vz)

    def to_dict(self, t_s: float = 0.0) -> dict[str, Any]:
        """Return JSON-serializable obstacle state at ``t_s``."""
        cx, cy, cz = self.center_at(t_s)
        vx, vy, vz = self.velocity_at(t_s)
        return {
            "id": self.id,
            "label": self.label or self.id,
            "shape": self.shape,
            "pos": [round(cx, 4), round(cy, 4), round(cz, 4)],
            "size": [round(v, 4) for v in self.size],
            "yaw_rad": round(self.yaw_rad, 4),
            "velocity": [round(vx, 4), round(vy, 4), round(vz, 4)],
            "lidar_reflectivity": self.lidar_reflectivity,
            "acoustic_reflectivity": self.acoustic_reflectivity,
            "emissivity": self.emissivity,
            "temp_c": self.temp_c,
        }


@dataclass(frozen=True)
class RayHit:
    """Closest 2D ray intersection result including surface metadata."""

    distance_m: float
    x_m: float
    y_m: float
    normal: tuple[float, float]
    incidence_rad: float
    obstacle: Obstacle


@dataclass
class Scene:
    """Proximity-operations scene holding obstacles and arena properties."""

    name: str
    obstacles: list[Obstacle]
    arena_size_m: tuple[float, float] = (2.5, 2.5)
    ambient_temp_c: float = 22.0

    def obstacle_states(self, t_s: float = 0.0) -> list[dict[str, Any]]:
        """Return JSON-serializable obstacle states at time ``t_s``."""
        return [obs.to_dict(t_s) for obs in self.obstacles]

    def moving_obstacles(self) -> list[Obstacle]:
        """Return obstacles with non-zero velocity."""
        return [obs for obs in self.obstacles if obs.is_moving]


def _intersect_circle(
    ox: float,
    oy: float,
    dx: float,
    dy: float,
    cx: float,
    cy: float,
    radius: float,
    max_range_m: float,
) -> tuple[float, tuple[float, float]] | None:
    """Intersect unit 2D ray ``o + t*d`` with circle ``(cx, cy, radius)``."""
    fx = ox - cx
    fy = oy - cy
    b = 2.0 * (fx * dx + fy * dy)
    c = fx * fx + fy * fy - radius * radius
    disc = b * b - 4.0 * c
    if disc < 0.0:
        return None
    sqrt_d = math.sqrt(disc)
    t1 = (-b - sqrt_d) * 0.5
    t2 = (-b + sqrt_d) * 0.5
    if 0.0 <= t1 <= max_range_m:
        t = t1
    elif 0.0 <= t2 <= max_range_m:
        # Ray origin lies inside the cylinder.
        t = t2
    else:
        return None
    hx = ox + t * dx
    hy = oy + t * dy
    nx = (hx - cx) / radius
    ny = (hy - cy) / radius
    return t, (nx, ny)


def _intersect_obb(
    ox: float,
    oy: float,
    dx: float,
    dy: float,
    cx: float,
    cy: float,
    half_x: float,
    half_y: float,
    yaw_rad: float,
    max_range_m: float,
) -> tuple[float, tuple[float, float]] | None:
    """Intersect unit 2D ray ``o + t*d`` with rotated box (slab method)."""
    cos_y = math.cos(yaw_rad)
    sin_y = math.sin(yaw_rad)
    # Transform origin relative to box center into box local frame.
    rx = ox - cx
    ry = oy - cy
    lox = rx * cos_y + ry * sin_y
    loy = -rx * sin_y + ry * cos_y
    ldx = dx * cos_y + dy * sin_y
    ldy = -dx * sin_y + dy * cos_y

    tmin = 0.0
    tmax = max_range_m
    hit_normal_local = (0.0, 0.0)
    eps = 1e-12

    if abs(ldx) < eps:
        if lox < -half_x or lox > half_x:
            return None
    else:
        inv = 1.0 / ldx
        tx1 = (-half_x - lox) * inv
        tx2 = (half_x - lox) * inv
        nx = -1.0
        if tx1 > tx2:
            tx1, tx2 = tx2, tx1
            nx = 1.0
        if tx1 > tmin:
            tmin = tx1
            hit_normal_local = (nx, 0.0)
        tmax = min(tmax, tx2)
        if tmin > tmax:
            return None

    if abs(ldy) < eps:
        if loy < -half_y or loy > half_y:
            return None
    else:
        inv = 1.0 / ldy
        ty1 = (-half_y - loy) * inv
        ty2 = (half_y - loy) * inv
        ny = -1.0
        if ty1 > ty2:
            ty1, ty2 = ty2, ty1
            ny = 1.0
        if ty1 > tmin:
            tmin = ty1
            hit_normal_local = (0.0, ny)
        tmax = min(tmax, ty2)
        if tmin > tmax:
            return None

    if tmin < 0.0 or tmin > max_range_m:
        return None

    lnx, lny = hit_normal_local
    if lnx == 0.0 and lny == 0.0:
        # Origin inside box: point normal opposite the ray direction.
        lnx, lny = -ldx, -ldy
    # Rotate outward normal back to world frame.
    wnx = lnx * cos_y - lny * sin_y
    wny = lnx * sin_y + lny * cos_y
    norm = math.hypot(wnx, wny) or 1.0
    return tmin, (wnx / norm, wny / norm)


def raycast_all_2d(
    scene: Scene,
    origin: tuple[float, float],
    angle_rad: float,
    max_range_m: float = 4.0,
    t_s: float = 0.0,
) -> list[RayHit]:
    """Return all 2D ray intersections sorted by ascending distance."""
    ox, oy = origin
    dx = math.cos(angle_rad)
    dy = math.sin(angle_rad)
    hits: list[RayHit] = []
    for obs in scene.obstacles:
        cx, cy, _ = obs.center_at(t_s)
        if obs.shape == "cylinder":
            res = _intersect_circle(ox, oy, dx, dy, cx, cy, obs.size[0], max_range_m)
        elif obs.shape == "box":
            res = _intersect_obb(
                ox, oy, dx, dy, cx, cy, obs.size[0] * 0.5, obs.size[1] * 0.5, obs.yaw_rad, max_range_m
            )
        else:
            raise ValueError(f"unsupported obstacle shape: {obs.shape!r}")
        if res is None:
            continue
        dist, (nx, ny) = res
        cos_inc = max(0.0, min(1.0, -(dx * nx + dy * ny)))
        hits.append(
            RayHit(
                distance_m=dist,
                x_m=ox + dist * dx,
                y_m=oy + dist * dy,
                normal=(nx, ny),
                incidence_rad=math.acos(cos_inc),
                obstacle=obs,
            )
        )
    hits.sort(key=lambda h: h.distance_m)
    return hits


def raycast_2d(
    scene: Scene,
    origin: tuple[float, float],
    angle_rad: float,
    max_range_m: float = 4.0,
    t_s: float = 0.0,
) -> RayHit | None:
    """Cast a 2D ray in ``scene`` at ``t_s`` and return the closest :class:`RayHit`."""
    hits = raycast_all_2d(scene, origin, angle_rad, max_range_m=max_range_m, t_s=t_s)
    return hits[0] if hits else None


def default_prox_ops_scene() -> Scene:
    """Build the default ~2.5 m x 2.5 m bench / proximity-ops arena.

    Includes:
        * ``panel_front_left``: angled bare aluminum panel (low IR emissivity
          ``0.15`` causing MLX90640 error; hard angled face prone to ultrasonic
          multipath ghosts).
        * ``kapton_target``: warm Kapton-taped cylinder (high IR emissivity
          ``0.88`` so MLX90640 tracks its temperature accurately).
        * ``dark_matte_box``: dark anodized obstacle (low ``lidar_reflectivity``
          causing RPLIDAR dropouts while sonar and radar still detect it).
        * ``moving_target``: translating cylinder providing non-zero Doppler
          radial velocity for the HLK-LD2450 radar.
        * ``rear_bracket``: rear-left obstacle outside the front sonar/radar FOV
          demonstrating 360-degree LiDAR coverage vs forward blind spots.
    """
    obstacles = [
        Obstacle(
            id="panel_front_left",
            shape="box",
            pos=(0.95, 0.48, 0.0),
            size=(0.22, 0.38, 0.42),
            yaw_rad=0.52,
            lidar_reflectivity=0.82,
            acoustic_reflectivity=0.96,
            emissivity=0.15,
            temp_c=42.0,
            label="Bare aluminum panel",
        ),
        Obstacle(
            id="kapton_target",
            shape="cylinder",
            pos=(0.92, -0.04, 0.0),
            size=(0.14, 0.14, 0.38),
            lidar_reflectivity=0.88,
            acoustic_reflectivity=0.88,
            emissivity=0.88,
            temp_c=46.0,
            label="Kapton-taped thermal target",
        ),
        Obstacle(
            id="dark_matte_box",
            shape="box",
            pos=(0.76, -0.58, 0.0),
            size=(0.24, 0.28, 0.36),
            yaw_rad=-0.28,
            lidar_reflectivity=0.10,
            acoustic_reflectivity=0.92,
            emissivity=0.92,
            temp_c=28.0,
            label="Dark anodized obstacle",
        ),
        Obstacle(
            id="moving_target",
            shape="cylinder",
            pos=(1.32, 0.32, 0.0),
            size=(0.11, 0.11, 0.34),
            velocity=(-0.08, -0.24, 0.0),
            motion_bounds=((1.22, 1.52), (-0.72, 0.72)),
            lidar_reflectivity=0.82,
            acoustic_reflectivity=0.86,
            emissivity=0.85,
            temp_c=35.0,
            label="Moving prox-ops target",
        ),
        Obstacle(
            id="rear_bracket",
            shape="box",
            pos=(-0.82, 0.62, 0.0),
            size=(0.20, 0.42, 0.36),
            yaw_rad=-0.42,
            lidar_reflectivity=0.86,
            acoustic_reflectivity=0.95,
            emissivity=0.18,
            temp_c=23.5,
            label="Rear mount bracket",
        ),
    ]
    return Scene(
        name="default_prox_ops",
        obstacles=obstacles,
        arena_size_m=(2.5, 2.5),
        ambient_temp_c=22.0,
    )
