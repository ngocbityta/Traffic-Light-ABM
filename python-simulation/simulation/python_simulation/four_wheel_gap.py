"""Opt-in, distance-parametrized gap seeking for rigid four-wheel vehicles.

Engineering priors, not calibrated field observations. No changes to IDM,
signals, rewards or the legacy lane-change policy when disabled.
"""
from dataclasses import dataclass, replace
from collections import Counter
import copy
import math

try:
    from .vehicle_geometry import Pose, SUBLANE_WIDTH, footprint, polygons_overlap
except ImportError:
    from vehicle_geometry import Pose, SUBLANE_WIDTH, footprint, polygons_overlap


@dataclass(frozen=True)
class Profile:
    speed: float = 4.0
    reach: float = 60.0
    # 30/11/2026: a car decides while it still rolls up to the queue
    # (15 m, was 12 m), and crawls out within the simulator's heading cone
    # (0.3 rad, CAR_HEADING_SLOPE; was 0.2 rad, the flowing-traffic value).
    leader_gap: float = 15.0
    gain: float = 2.0
    row_gain: float = 1.5
    cooldown: float = 3.0
    margin: float = 0.2
    lateral_speed: float = 0.6
    lateral_accel: float = 1.0
    angle: float = 0.3
    radius: float = 6.0
    follower_brake: float = 2.0


DEFAULTS = {"car": Profile(), "heavy": Profile(
    speed=3.0, reach=80.0, leader_gap=16.0, gain=4.0, cooldown=5.0,
    margin=0.3, lateral_speed=0.35, lateral_accel=0.6, angle=0.12,
    radius=11.6, follower_brake=1.5)}


def profiles(overrides=None):
    if overrides is not None and not isinstance(overrides, dict):
        raise ValueError("lateral_params must be an object")
    result = dict(DEFAULTS)
    for kind, values in (overrides or {}).items():
        if kind not in result or not isinstance(values, dict):
            raise ValueError("lateral_params requires car/heavy parameter objects")
        if set(values) - set(Profile.__dataclass_fields__):
            raise ValueError("Unknown lateral parameter")
        for name, value in values.items():
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
                raise ValueError(f"Invalid lateral parameter {kind}.{name}")
        result[kind] = replace(result[kind], **values)
        if result[kind].angle >= math.pi / 4:
            raise ValueError("Lateral heading angle must be below pi/4")
    return result


@dataclass(frozen=True)
class Path:
    start: float
    distance: float
    origin: float
    target: float
    speed: float
    road: str
    road_start: float = 0.0

    def progress(self, position):
        return min(1.0, max(0.0, (position - self.start) / self.distance))

    def shift(self, position):
        u = self.progress(position)
        return self.origin + (self.target - self.origin) * (10*u**3 - 15*u**4 + 6*u**5)

    def slope(self, position):
        u = self.progress(position)
        return (self.target - self.origin) / self.distance * 30*u*u*(1-u)**2

    def pose(self, geometry, position, axle_offset=0.0):
        path_position = position - axle_offset
        base = geometry.pose(position-self.road_start, self.shift(path_position))
        # Derive the sign from the road implementation's offset convention.
        lateral = geometry.pose(position-self.road_start, self.shift(path_position) + 1.0)
        slope = self.slope(path_position)
        tx = base.tx + slope * (lateral.x - base.x)
        ty = base.ty + slope * (lateral.y - base.y)
        norm = math.hypot(tx, ty)
        return Pose(base.x, base.y, tx/norm, ty/norm, math.atan2(ty, tx), position)


def make_path(v, target, profile):
    d = abs(target - v.current_lateral_shift)
    cruise = min(profile.speed, max(1.0, v.speed))
    # Conservative derivative bounds for the quintic smoothstep: 1.875, 6.
    length = max(2.0, 1.875*d / math.tan(profile.angle),
                 math.sqrt(6*d*profile.radius),
                 1.875*d*cruise/profile.lateral_speed,
                 math.sqrt(6*d*cruise**2/profile.lateral_accel))
    return Path(v.position, length, v.current_lateral_shift, target,
                cruise, v.road,
                0.0 if v.road == v.in_road else v.approach_end)


class GapSeeking:
    def __init__(self, car=False, heavy=False, params=None, junction=False):
        self.junction = junction
        self.enabled = {"car": car, "heavy": heavy}
        self.profiles = profiles(params)
        self.counts = Counter()

    def reject(self, v, reason):
        self.counts[(v.kind, reason)] += 1

    def candidate(self, sim, v, lane, lane_maps, stop_gap):
        """Check a complete approach path before committing any live state.

        Neighbours' current and target bands are reserved. Constant-speed
        predictions are checked in addition to their current positions; each
        tick retains the simulator's dynamic body and longitudinal guards.
        """
        p = self.profiles[v.kind]
        p = replace(p, radius=max(p.radius, sim.vehicle_params[v.kind].get("min_turn_radius", p.radius)))
        target = (lane + (v.occupied - 1)/2) * SUBLANE_WIDTH
        target = sim._regular_shift(v.road, v.occupied, target)
        # The quintic path stays between origin and target. Do not start it
        # from outside the permitted strip after a seam or recovery move.
        if v.current_lateral_shift > sim._regular_shift(
                v.road, v.occupied, v.current_lateral_shift) + 1e-9:
            self.reject(v, "road_edge")
            return None
        path = make_path(v, target, p)
        if path.distance + (2.0 if v.road == v.in_road else 0.5) >= stop_gap:
            self.reject(v, "stop_room")
            return None
        follower = None
        if lane_maps is not None:
            _, _, follower, gap = sim._neighbors(v, lane, lane_maps)
        if follower is not None:
            if sim._idm(follower, gap, v.speed) < -min(p.follower_brake, follower.decel):
                self.reject(v, "follower_braking")
                return None
        # A copied vehicle preserves the rigid two-axle state without changing
        # the real vehicle's rear axle during candidate evaluation.
        probe = copy.copy(v)
        probe.creation_id = -v.creation_id - 1
        sim._axle_cache.clear()
        probe.gap_path = path
        geometry = sim._geometry_roads[v.road]
        width = sim.roads[v.road]["num_lanes"] * SUBLANE_WIDTH
        neighbours = [o for o in sim.vehicles if o is not v and o.road == v.road
                      and abs(o.position-v.position) < path.distance + 100 + o.length]
        n = math.ceil(path.distance / 0.2)
        prior_pose = None
        for i in range(n+1):
            position = path.start + path.distance*i/n
            probe.position = position
            probe.current_lateral_shift = path.shift(position)
            if probe.wheelbase > 0:
                pose = sim._rigid_pose(probe)
                front, rear, sf = sim._axles(probe)
                probe.rear_axle, probe.front_axle_s = rear, sf
            else:
                pose = path.pose(geometry, position)
            steering_pose = front if probe.wheelbase > 0 else path.pose(geometry, position)
            if prior_pose is not None:
                ds = math.hypot(steering_pose.x-prior_pose.x, steering_pose.y-prior_pose.y)
                dh = math.atan2(math.sin(steering_pose.heading-prior_pose.heading),
                                math.cos(steering_pose.heading-prior_pose.heading))
                curvature = abs(dh) / max(ds, 1e-9)
                if curvature > min(1/p.radius, p.lateral_accel/path.speed**2) + 1e-6:
                    self.reject(v, "curvature")
                    return None
            prior_pose = steering_pose
            own = footprint(pose, length=v.length+0.05, width=2*(v.half_width+p.margin+0.025))
            # Entire rectangle must remain within this road's physical strip.
            base = geometry.pose(position-path.road_start, 0.0)
            side = geometry.pose(position-path.road_start, 1.0)
            nx, ny = side.x-base.x, side.y-base.y
            for x, y in own:
                offset = (x-base.x)*nx + (y-base.y)*ny
                if offset < -SUBLANE_WIDTH/2 or offset > width-SUBLANE_WIDTH/2:
                    self.reject(v, "road_edge")
                    return None
            t = (position-path.start) / max(0.5, v.speed)
            for other in neighbours:
                # Preserve a stopped leader's space; reserve both endpoints
                # of moving neighbours' prediction, plus intervening motion.
                lo = other.position
                hi = lo + other.speed*t
                shifts = (other.current_lateral_shift, other.target_lateral_shift)
                centre = (lo+hi)/2
                shape = footprint(geometry.pose(centre-path.road_start, sum(shifts)/2),
                    length=other.length+(hi-lo)+0.05,
                    width=2*sim._half_width(other)+abs(shifts[1]-shifts[0])+0.05)
                if polygons_overlap(own, shape):
                    self.reject(v, "swept_body")
                    return None
        self.counts[(v.kind, "feasible")] += 1
        return path
