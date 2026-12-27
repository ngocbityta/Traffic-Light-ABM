"""Deterministic safe-mode release timing for queued vehicles.

This standalone helper is intended for an optional Python simulation mode. It
does not alter GAMA parity behavior. Positions are metres along each road,
increasing toward the stop line; lane keys distinguish road and sublane.

Defaults are synthetic engineering values for exercising staggered release,
not calibrated measurements for the Le Van Luong intersection.
"""

from __future__ import annotations

from dataclasses import dataclass
import bisect
import hashlib
import math
from typing import Hashable, Iterable

if __package__:
    from .vehicle_geometry import LATERAL_CLEARANCE
else:
    from vehicle_geometry import LATERAL_CLEARANCE


@dataclass(frozen=True)
class StartupVehicle:
    vehicle_id: Hashable
    road_id: Hashable
    sublane: Hashable
    position: float
    speed: float
    stop_line_position: float
    committed: bool = False
    occupied: int = 1
    length: float = 4.5
    lateral_shift: float | None = None
    half_width: float | None = None
    acceleration: float = 2.0
    standstill_gap: float = 1.0
    deceleration: float = 3.0
    signal_queued: bool = True


class SafeStartupScheduler:
    """Schedule stopped queues after green with deterministic reaction delays.

    Call :meth:`update` once per simulation tick with a coherent snapshot of
    vehicles. On green onset, stopped vehicles are ordered front-to-back in
    each road. With reactive timing the reaction clock starts once the actual
    bumper gap and lateral space allow departure. With fixed timing,
    overlapping sublane footprints receive staggered release times.
    Sublane identifiers must be integer indices. A release gives permission to
    move. Normal car-following and stop-line checks still constrain motion.
    """

    def __init__(
        self,
        *,
        seed: int = 0,
        reaction_delay: float = 0.6,
        discharge_headway: float = 0.8,
        stopped_speed: float = 0.1,
        reactive: bool = False,
        clearance: float = 1.0,
    ) -> None:
        if reaction_delay < 0 or discharge_headway < 0 or stopped_speed < 0 or clearance < 0:
            raise ValueError("delay, headway, stopped_speed and clearance must be nonnegative")
        self.seed = int(seed)
        self.reaction_delay = float(reaction_delay)
        self.discharge_headway = float(discharge_headway)
        self.stopped_speed = float(stopped_speed)
        self.reactive = bool(reactive)
        # Bumper gap (m) the movement guard keeps behind a body on the approach.
        self.clearance = float(clearance)
        self._green = False
        self._green_since: float | None = None
        self._release_at: dict[Hashable, float] = {}
        self._released: set[Hashable] = set()

    def __setstate__(self, state):
        self.__dict__.update(state)
        self.__dict__.setdefault("reactive", False)
        self.__dict__.setdefault("clearance", 1.0)
        self.__dict__.setdefault("_released", set())

    def reset(self) -> None:
        """Clear all signal-cycle state; stable ID delays remain reproducible."""
        self._green = False
        self._green_since = None
        self._release_at.clear()
        self._released.clear()

    @property
    def green(self):
        return self._green

    def update(
        self,
        now: float,
        green: bool,
        vehicles: Iterable[StartupVehicle],
    ) -> frozenset[Hashable]:
        """Return IDs allowed to resume this tick; red always returns empty.

        A new green schedules the snapshot once. Vehicles already committed to
        the junction are exempt from startup delay and are returned immediately
        while green. A red tick clears the previous schedule so the next green
        gets a fresh queue ordering and start time.
        """
        now = float(now)
        if not green:
            self.reset()
            return frozenset()

        items = tuple(vehicles)
        if any(v.occupied < 1 for v in items):
            raise ValueError("occupied must be at least 1 sublane")
        if any((v.lateral_shift is None) != (v.half_width is None) for v in items):
            raise ValueError("lateral_shift and half_width must be supplied together")
        if not self._green:
            self._green = True
            self._green_since = now
            queues: dict[Hashable, list[StartupVehicle]] = {}
            for v in items:
                if (not v.committed and (not self.reactive or v.signal_queued) and
                        v.speed <= self.stopped_speed and v.position <= v.stop_line_position):
                    queues.setdefault(v.road_id, []).append(v)
            for queue in queues.values():
                queue.sort(key=lambda v: (-v.position, str(v.vehicle_id)))
                lane_release: dict[int, float] = {}
                for v in queue:
                    if self.reactive:
                        # No countdown until the rider can see an actual opening.
                        self._release_at[v.vehicle_id] = math.inf
                        continue
                    release = now + self._reaction(v.vehicle_id)
                    footprint = range(int(v.sublane), int(v.sublane) + v.occupied)
                    for lane in footprint:
                        if lane in lane_release:
                            release = max(release, lane_release[lane] + self.discharge_headway)
                    self._release_at[v.vehicle_id] = release
                    for lane in footprint:
                        lane_release[lane] = release

        if self.reactive:
            self._update_openings(now, items)
            return frozenset(v.vehicle_id for v in items if not self.is_pending(v.vehicle_id))

        return frozenset(
            v.vehicle_id
            for v in items
            if v.committed or v.vehicle_id not in self._release_at
            or self._release_at[v.vehicle_id] <= now
        )

    def _update_openings(self, now, items):
        present = {v.vehicle_id for v in items}
        for vehicle_id in self._release_at.keys() - present:
            del self._release_at[vehicle_id]
            self._released.discard(vehicle_id)

        roads = {}
        for v in items:
            roads.setdefault(v.road_id, []).append(v)
        for traffic in roads.values():
            traffic.sort(key=lambda v: v.position)
            positions = [v.position for v in traffic]
            longest = max(v.length for v in traffic)
            largest_gap = max(v.standstill_gap for v in traffic)
            for index, v in enumerate(traffic):
                if not self.is_pending(v.vehicle_id):
                    continue
                # Reserve enough room to launch over a discharge headway and
                # brake comfortably if the opening closes again. As in the
                # ordinary movement guard, both vehicles' bumper gaps count.
                headway = self.discharge_headway
                launch_speed = v.speed + v.acceleration * headway
                travel = ((v.speed + launch_speed) * headway / 2.0 +
                          launch_speed ** 2 / (2.0 * max(0.1, v.deceleration)))
                furthest = (v.position + (v.length + longest) / 2.0 + travel +
                            max(self.clearance, v.standstill_gap, largest_gap))
                end = bisect.bisect_right(positions, furthest)
                blocked = False
                for j in range(index + 1, end):
                    lead = traffic[j]
                    room = travel + max(self.clearance, v.standstill_gap, lead.standstill_gap)
                    if lead.position - v.position - (lead.length + v.length) / 2 >= room:
                        continue
                    if v.lateral_shift is not None and lead.lateral_shift is not None:
                        overlaps = (abs(lead.lateral_shift - v.lateral_shift) <
                                    v.half_width + lead.half_width + LATERAL_CLEARANCE)
                    else:
                        overlaps = (v.sublane < lead.sublane + lead.occupied and
                                    lead.sublane < v.sublane + v.occupied)
                    if overlaps:
                        blocked = True
                        break
                if v.committed:
                    self._released.add(v.vehicle_id)
                elif blocked:
                    self._release_at[v.vehicle_id] = math.inf
                else:
                    if self._release_at[v.vehicle_id] == math.inf:
                        self._release_at[v.vehicle_id] = now + self._reaction(v.vehicle_id)
                    if now >= self._release_at[v.vehicle_id]:
                        self._released.add(v.vehicle_id)

    def release_time(self, vehicle_id: Hashable) -> float | None:
        """Scheduled release time, or ``None`` if this ID is not queued."""
        return self._release_at.get(vehicle_id)

    def released(self, vehicle_id: Hashable) -> bool:
        """Whether a reactive queue member has received its start permission."""
        return vehicle_id in self._released

    @property
    def has_pending(self) -> bool:
        """Whether any onset-queued vehicle still needs a reactive update."""
        return len(self._release_at) > len(self._released)

    def is_pending(self, vehicle_id: Hashable) -> bool:
        """Whether this queued ID is still waiting for a reactive opening."""
        return (vehicle_id in self._release_at and
                vehicle_id not in self._released)

    @staticmethod
    def constrain_position(
        proposed_position: float,
        stop_line_position: float,
        *,
        green: bool,
        committed: bool = False,
    ) -> float:
        """Clamp red-light motion at the line (red positions cannot exceed it)."""
        proposed_position = float(proposed_position)
        if green or committed:
            return proposed_position
        return min(proposed_position, float(stop_line_position))

    def _reaction(self, vehicle_id: Hashable) -> float:
        if self.reaction_delay == 0:
            return 0.0
        raw = f"{self.seed}\0{vehicle_id}".encode("utf-8")
        integer = int.from_bytes(hashlib.blake2b(raw, digest_size=8).digest(), "big")
        # Map to [0, reaction_delay], with deterministic, platform-stable math.
        unit = integer / ((1 << 64) - 1)
        return unit * self.reaction_delay

