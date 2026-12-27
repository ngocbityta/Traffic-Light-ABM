"""SUMO-inspired negotiation of crossing movements inside a two-phase junction.

This module replaces a central "reserve the whole connector" arbiter with the
two-layer logic SUMO uses for unprotected movements (``MSLink::opened`` /
``blockedByFoe`` before the junction and ``MSLink::getLeaderInfo`` +
``MSVehicle::isLeader`` inside it), adapted to a sublane/non-lane-based layout:

* Conflict *zones* are computed per pair of **sublane paths** (one path per
  connector, lateral sublane and vehicle width). Two paths only conflict where
  their centre lines come closer than the half widths plus a lateral margin, so
  a motorbike whose sublane path passes beside a waiting group is not blocked.
  This is what lets two-wheelers *filter* (lach) through the conflict area.
* Each tick every pair of vehicles that share a zone gets an *order* (who goes
  first). The second vehicle receives a stop target just before its zone entry
  and approaches it with the normal car-following law; it may still "advance"
  (SUMO ``jmAdvance``) when it cannot arrive before the first has cleared.
* Right of way follows the turn rank (through > right > left, SUMO major/minor
  links). A minor vehicle may take the zone first when the major one can still
  brake comfortably and arrives late enough (SUMO ``jmTimegapMinor``). SUMO's
  ``impatience`` shifts the major's arrival towards its braking arrival
  (``computeFoeArrivalTimeBraking``); here impatience also grows with group
  size, following Vu & Shimizu (2010): the size of a left-turn motorbike group
  makes its leaders more aggressive. This produces forcing (chen ngang) and
  group crossing as emergent behaviour, while the major vehicle still reacts
  physically because it then yields at its own zone entry.
* Vehicles already inside a zone, vehicles that can no longer stop, and
  vehicles clearing the junction after their phase ended go first.

All quantities are metres/seconds. Path coordinates ``s`` are connector
progress; vehicles still on the approach have negative ``front`` values.
"""

from __future__ import annotations

from dataclasses import dataclass, field, replace
import heapq
import math
import zlib
from typing import Callable, Iterable

import numpy as np

try:
    import cython
except ImportError:
    if __package__:
        from ._native import cython
    else:
        from _native import cython

if __package__:
    from .vehicle_geometry import LATERAL_CLEARANCE, SUBLANE_WIDTH
else:
    from vehicle_geometry import LATERAL_CLEARANCE, SUBLANE_WIDTH

TURN_RANK = {"through": 0, "right": 1, "left": 2, "uturn": 3}
# A left-turn group holds the gap only against a through vehicle moving at
# least this fast (m/s): see NegotiationParams.group_claim_window.
CLAIM_FOE_SPEED = 2.0
# movement id -> corridor (pure function of the string; read ~10^4 times a tick)
_CORRIDORS: dict[str, str] = {}
INF = math.inf
OPPOSITE = {"NE": "SW", "SW": "NE", "SE": "NW", "NW": "SE"}
# Counters of the claims of a creeping U-turner (``uturn_creep_claim``), undone
# with the claims when it holds instead.
_CLAIM_STATS = ("uturn_claim", "uturn_claim_right", "uturn_claim_held")
# Reasons of a hold that the loop procedures may not change (22/12/2026): a body
# in the shared zone, a vehicle that can no longer stop, a follower behind its
# leader, and the right of way of a vehicle left over from the previous phase.
FIXED_REASONS = frozenset(("in_zone", "both_in_zone", "cannot_stop", "diverge", "clearing"))
# Lateral reach (m) of a rider that filters past the vehicle holding it in the
# box. It was "two sublanes" when a sublane was 1.05 m wide; with 0.80 m sublanes
# two of them (1.6 m) hardly ever cleared a foe (22/12/2026).
FILTER_REACH = 2.1
FILTER_OFFSETS = tuple(sign * k for k in range(1, max(1, round(FILTER_REACH / SUBLANE_WIDTH)) + 1)
                       for sign in (1, -1))
# Claims: the holder takes a zone ahead of the held vehicle and can give it back.
CLAIM_REASONS = frozenset(("ahead", "forced", "group", "weave"))


@dataclass(frozen=True)
class Zone:
    a_in: float
    a_out: float
    b_in: float
    b_out: float
    kind: str  # "cross", "merge" (same exit) or "diverge" (same entry)

    def swapped(self):
        return Zone(self.b_in, self.b_out, self.a_in, self.a_out, self.kind)


@dataclass(frozen=True)
class PathSample:
    points: np.ndarray  # (n, 2)
    s: np.ndarray       # (n,)
    half_width: float
    length: float


class ZoneMap:
    """Lazily computed conflict zones between sublane paths.

    ``sampler(movement_id)`` must return a :class:`PathSample`. Zones are the
    contiguous stretches where the two centre lines are closer than
    ``half_width_a + half_width_b + lateral_margin``.
    """

    CACHE_LIMIT = 200_000

    def __init__(self, sampler: Callable[[str], PathSample],
                 lateral_margin=0.2, split_gap=1.5, moto_margin=None):
        self.sampler = sampler
        self.lateral_margin = float(lateral_margin)
        # Between two motorcycles (half widths up to 0.4 m).
        self.moto_margin = self.lateral_margin if moto_margin is None else float(moto_margin)
        self.split_gap = float(split_gap)
        self._cache: dict[tuple[str, str], tuple[Zone, ...]] = {}
        self._oriented: dict[tuple[str, str], tuple[Zone, ...]] = {}
        self._samples: dict[str, PathSample] = {}

    def sample(self, movement):
        if movement not in self._samples:
            self._samples[movement] = self.sampler(movement)
        return self._samples[movement]

    def zones(self, a: str, b: str) -> tuple[Zone, ...]:
        # Both orientations are memoised: the swapped tuple used to be
        # rebuilt on every call (hundreds of thousands per 1,000 ticks).
        cached = self._oriented.get((a, b))
        if cached is not None:
            return cached
        if a == b:
            return ()
        key = (a, b) if a < b else (b, a)
        if key not in self._cache:
            if len(self._cache) >= self.CACHE_LIMIT:
                # Pure function of the two band ids: dropping entries only
                # costs recomputation. Band ids are quantised, but their
                # pairs still grew by ~60,000 per simulated 15 min.
                self._cache.clear()
                self._oriented.clear()
            self._cache[key] = self._compute(*key)
        zones = self._cache[key]
        zones = zones if key[0] == a else tuple(z.swapped() for z in zones)
        self._oriented[(a, b)] = zones
        return zones

    def _compute(self, a, b):
        pa, pb = self.sample(a), self.sample(b)
        thr = pa.half_width + pb.half_width + (
            self.moto_margin if pa.half_width <= 0.4 and pb.half_width <= 0.4
            else self.lateral_margin)
        lo_a, hi_a = pa.points.min(0) - thr, pa.points.max(0) + thr
        lo_b, hi_b = pb.points.min(0), pb.points.max(0)
        if (hi_a < lo_b).any() or (hi_b < lo_a).any():
            return ()
        dx = pa.points[:, None, 0] - pb.points[None, :, 0]
        dy = pa.points[:, None, 1] - pb.points[None, :, 1]
        # Add the two squared coordinates directly. For integer samples,
        # preserve the accumulator dtype NumPy uses for sum().
        sum_dtype = dx[:0].sum().dtype if dx.dtype.kind in "iu" else dx.dtype
        close = np.add(dx * dx, dy * dy, dtype=sum_dtype) < thr * thr
        rows = np.flatnonzero(close.any(1))
        if rows.size == 0:
            return ()
        step_a = pa.s[1] - pa.s[0] if pa.s.size > 1 else 1.0
        breaks = np.flatnonzero(np.diff(rows) * step_a > self.split_gap)
        runs = np.split(rows, breaks + 1)
        out = []
        for run in runs:
            cols = np.flatnonzero(close[run].any(0))
            a_in, a_out = float(pa.s[run[0]]), float(pa.s[run[-1]])
            b_in, b_out = float(pb.s[cols.min()]), float(pb.s[cols.max()])
            eps_a = 1.5 * step_a
            eps_b = 1.5 * (pb.s[1] - pb.s[0] if pb.s.size > 1 else 1.0)
            if a_in <= eps_a and b_in <= eps_b:
                kind = "diverge"
            elif a_out >= pa.length - eps_a and b_out >= pb.length - eps_b:
                kind = "merge"
            else:
                kind = "cross"
            out.append(Zone(a_in, a_out, b_in, b_out, kind))
        return tuple(out)


@dataclass
class Agent:
    vid: str
    movement: str          # sublane path id, e.g. "NE_SW@3:1"
    arm: str
    turn: str
    front: float           # front position along the path (connector progress)
    length: float
    speed: float
    accel: float
    decel: float           # comfortable deceleration
    max_decel: float       # emergency deceleration
    min_gap: float
    desired: float
    motorbike: bool
    on_junction: bool      # front has crossed the stop line
    arm_green: bool
    wait_time: float = 0.0
    group_size: int = 1
    # Motorcycles in its left-turn group (Vu & Shimizu 2010 grouping:
    # members within 4 m of the next member, same movement), itself included.
    group_moto: int = 1
    road: str = ""
    hold_time: float = 0.0  # time held by a junction stop target at low speed
    commit_time: float | None = None  # passed its wait point (SUMO conflict entry)
    passive: bool = False  # red-arm approach vehicle: only seam following
    stalled: bool = False  # stopped behind its own leader: "will not pass" (SUMO willPass)
    lateral_shift: float = 0.0
    half_width: float = 0.35
    connector_shift: float = 0.0
    # Lateral interval (connector coordinates) the body centre sweeps: its
    # shift now and the shift it is moving to. None: use ``connector_shift``.
    connector_span: tuple | None = None
    # Pose in the plane (centre and unit heading); None when unknown.
    xy: tuple | None = None
    heading: tuple | None = None
    # Points along the axis of a long rigid body (rear quarter, centre,
    # front quarter) with its heading, ((x, y, tx, ty), ...); None for cars
    # and motorbikes.
    units: tuple | None = None
    # U-turners only (MO_HINH_QUAY_DAU.md sections 2.8, 7.2): coordinate of the
    # merge point M on the connector (-1: unknown, the zone end is used) and
    # the physical metres per metre of connector progress, one value per
    # ``scale_step`` metres (None: 1).
    merge_s: float = -1.0
    path_scale: object = None
    scale_step: float = 0.5
    # First point the vehicle must keep clear while waiting for its whole turn.
    # An off-median U-turning car crosses its own arm's left-turn corridor
    # immediately after the stop line, even when that corridor is empty.
    uturn_wait_line: float = INF
    # Seconds since the vehicle's own signal head turned green (split plan);
    # INF when unknown or not green.
    green_age: float = INF
    # The signal of the arm is plain green: not yellow (a "go" decision of the
    # yellow phase) and not all-red. Read by the creeping U-turner that claims
    # the lane (``NegotiationParams.uturn_creep_claim``, 05/12/2026) only.
    clean_green: bool = True
    # Seconds of green left, yellow not counted (``SimulatorAdapter`` reads
    # ``sim._green_remaining()``); inf when unknown. Read by the creeping
    # U-turner (``uturn_creep_claim``, 05/12/2026): it does not move past its
    # stop line unless the green lasts for the whole turn.
    green_left: float = INF
    # Left turners: path coordinates between which they cross the opposing through
    # stream, whether somebody is coming or not (22/12/2026). -INF: unknown, or not a
    # left turner.
    stream_in: float = -INF
    stream_out: float = -INF

    @property
    def back(self):
        return self.front - self.length

    @property
    def corridor(self):
        movement = self.movement
        corridor = _CORRIDORS.get(movement)
        if corridor is None:
            corridor = _CORRIDORS[movement] = movement.replace("#", "@").split("@", 1)[0]
        return corridor


@dataclass
class NegotiationParams:
    # SUMO jmTimegapMinor (default 1 s). Two-wheelers accept tighter gaps.
    timegap_car: float = 1.0
    timegap_moto: float = 0.5
    # Minimum post-encroachment time when passing *behind* a foe.
    follow_gap_car: float = 0.5
    follow_gap_moto: float = 0.3
    # SUMO vType impatience + waiting-time growth (--time-to-impatience).
    impatience_base_car: float = 0.0
    impatience_base_moto: float = 0.2
    time_to_impatience_car: float = 30.0
    time_to_impatience_moto: float = 40.0
    # Group pressure (Vu & Shimizu 2010): extra impatience per extra member.
    group_gain: float = 0.1
    group_cap: float = 0.5
    impatience_max: float = 0.9
    # Starvation guard: a green vehicle held at a conflict for this long gets
    # maximum safe impatience and aged priority against vehicles that can stop.
    green_priority_after: float = 4.0
    # Fraction of max_decel a major vehicle is expected to use when forced.
    forced_decel_share: float = 1.0
    # Patience of a held major vehicle before it refuses to be forced again
    # (disabled by default: it starved left-turn groups in dense through flow).
    max_yield_car: float = math.inf
    max_yield_moto: float = math.inf
    # A held through vehicle lets creeping left turners cut in for this long
    # (s) before it pushes into the conflict zone itself.
    reclaim_after_car: float = 3.0
    reclaim_after_moto: float = 2.0
    # Longitudinal bunching (m) for a follower to join a crossing group:
    # Vu & Shimizu (2010) l0 = 4 m to the nearest member.
    group_gap: float = 4.0
    # Width (sublanes, from the inner edge of the connector) of the row that
    # left turners waiting in the junction spread into; riders beyond it
    # form a second row behind (observed at Le Van Luong - Hoang Dao Thuy:
    # one or two rows of about five motorbikes). With 5 the rows of two
    # opposing left turns never meet on this layout; with 6 NE_SE and SW_NW
    # overlap at 16-24 m. 0 keeps the rule before 28/11/2026 (two sublanes
    # either side, no band).
    left_row_width: int = 5
    # Through motorbikes held inside the junction spread over the free width
    # of their connector in the same way (28/11/2026); False keeps them in
    # their sublane behind the vehicle that holds them.
    through_rows: bool = True
    # ... out to the kerb edge of the connector (30/11/2026), not only the
    # sublanes the through corridor of the approach leads to. The free road
    # still ends before the path of any vehicle of another movement (own-arm
    # right turns included) that has yet to pass. Never towards the median,
    # where the opposing left turners wait. False keeps the corridor band.
    through_rows_wide: bool = True
    # Group claim (28/11/2026): once a left-turn group holds the gap (one of
    # its members stands in the stream's conflict zone or has just claimed a
    # zone ahead of a through vehicle), every member chained to it (fronts
    # and lateral positions within ``group_gap``) goes on against a through
    # vehicle that can still stop at ``logit_force_decel_share`` of its
    # emergency braking: the far vehicle brakes for the group instead of the
    # whole group stopping for it. Each claim lasts at most this many seconds
    # (observed: a group that has taken the gap clears in 3-4 s); then the
    # members fall back to their own gap acceptance. 0 disables it.
    # (In the model a group needs longer than in the field: its riders start
    # from rest one after another and the crossing is 15-25 m long.)
    group_claim_window: float = 5.0
    # Keep a crossing left group's paths clear (30/11/2026): a through or
    # right-turn vehicle that has to stop while a left-turn group is crossing
    # its stream stops before the path of every member of that group still
    # waiting inside the junction, not in it. Otherwise the stream moves up
    # into the gaps between the members' paths and pins the members on the
    # outside of the turn (those nearest their own through stream), while the
    # inner ones go. False keeps the stop at the first zone of the member that
    # holds the vehicle.
    left_keep_clear: bool = True
    # A left turner that stands and cannot use the zones it claimed (it waits
    # for another vehicle right ahead of them, or stands behind a standing
    # body) gives those claims up after this many seconds, so the through
    # vehicles it pinned go on instead of both standing (30/11/2026: the
    # front riders of both streams stood 2-3 s facing each other). Negative:
    # the rule before, ``squeeze_after`` and only at a wait point.
    claim_withdraw_after: float = 0.5
    # ... and a minor does not force a through vehicle to brake for a zone
    # it could not leave before its wait point further on (it would stand in
    # that lane, facing the vehicle).
    claim_clear_check: bool = True
    # Storage for minors waiting inside the junction, per approach, in
    # motorbike equivalents (car = 2). Further minors wait at the stop line.
    wait_storage: int = 10**6
    # Treat stopped+held vehicles as not passing (True) or only those stopped
    # behind their own leader (False).
    idle_rule: bool = False
    # New-phase vehicles may slip through gaps among leftovers (lach doan).
    weave: bool = True
    # Keep the box clear: a vehicle whose arm has just turned green waits at
    # the stop line while a vehicle left over from the previous phase still
    # has to cross its path. Without it, short phases (an exploring RL agent
    # switching every decision) fill the box from both directions and the
    # junction gridlocks permanently (14/11 audit, section 2.3).
    box_clear: bool = True
    # A wait cycle made only of bodies standing in each other's conflict
    # zones has no ordering left to change. After this many seconds the
    # longest-held vehicle is released to squeeze through (nhich qua): it
    # creeps forward under the body-overlap guard only.
    zone_margin: float = 0.2         # two sublane paths conflict where they come closer than half the
                                     # widths of the two vehicles plus this many metres
    zone_margin_moto: float = 0.2    # the same between two motorcycles
    # A turning vehicle that waits for a gap in front of a vehicle which stands and is
    # itself held, directly or through others, for the turning vehicle does not wait
    # any longer: the other one cannot come before it has moved (22/12/2026).
    release_loop_gaps: bool = True
    # A turning vehicle does not wait for another one that stands before their common
    # zone and waits there for a gap of its own (22/12/2026): a car stood 11 s in front
    # of an opposing left-turning truck that was going nowhere.
    pass_waiting_minor: bool = True
    # A vehicle that a third one makes stop before the common zone is not coming (SUMO:
    # ``willPass`` is false), 22/12/2026. A committed vehicle that stands there lets the
    # others pass: a car in a U-turn that waited for the left turners of its own arm held
    # eight opposing vehicles for 4 s. And a turning vehicle at its decision point goes
    # when the through vehicle has to stop for somebody else anyway, so that one
    # interruption of the stream serves all who wait for it.
    held_not_coming: bool = True
    # Of two vehicles whose bodies are in one zone the one further through goes first. If
    # the body guard has stopped it at the body of the other one, which nothing else holds,
    # the other one goes first, for this many seconds after the last contact (22/12/2026).
    # A car in a U-turn stood for 45 s, and a whole stream with it, behind the front
    # corner of a rider who waited for the car. 0: off.
    contact_memory: float = 3.0
    # A left turner does not start to cross the opposing through stream when it would have
    # to stop in it (22/12/2026): it waits before the first zone of the stream until it can
    # take them all, and crosses in one go. Taking the zones one by one left riders standing
    # in the stream, each held by a through rider who stood for the next of them.
    left_clear_stream: bool = True
    # A left turner whose whole crossing is granted commits once it can no longer stop
    # comfortably before the opposing stream, like a U-turner (condition C_A). Its gaps
    # used to be judged again in every step: a through rider that rolled a little
    # faster, or had waited its time, stopped it from 5 m/s inside the stream, where it
    # held 10 to 20 vehicles for up to 15 s (23/12/2026).
    left_commit: bool = True
    # One draw per left turner, as for the U-turns, instead of one per opposing vehicle
    # (22/12/2026): the same critical gap for every vehicle of the stream ("consistent
    # driver" of the gap acceptance literature). With independent draws a turner that
    # meets ten vehicles accepts one of ten bad gaps, and refuses one of ten good ones.
    consistent_drivers: bool = True
    # Behind a vehicle that is already in a merging zone and moves, the other one follows
    # it instead of waiting until it has left the box (22/12/2026), before the zone or,
    # if both are in it, on the spot (23/12/2026): its
    # stop point is as far from the end of the common path as the rear of the first.
    merge_follow: bool = True
    # The stop point behind it is also not beyond the body of the first as it stands now: a
    # car that merges out of a U-turn still lies across the lane when its front is in the
    # common path (22/12/2026).
    merge_follow_body: bool = True
    # Where two paths merge, the one who goes first is out of the way of the other once its
    # rear is past the start of the common path: the other one follows it. Both used to be
    # compared with the end of the common path (22/12/2026): a car in a U-turn stopped
    # riders who would have passed the merge well before it, for up to 10 s.
    merge_times: bool = True
    # A right turner merges into a through stream with green only where the stream leaves
    # room for it; it never makes a moving through vehicle brake (22/12/2026: right turners
    # on red, who may go "with caution", held up riders in the exit of Le Van Luong).
    right_turns_force: bool = False
    # A vehicle that yields to one on the move slows down so that it arrives when the other
    # one has left, instead of preparing to stop before the zone, as long as it could still
    # stop there at ``adapt_decel`` (22/12/2026). Off: in the 40 runs of the first
    # calibration design it made the 85th percentiles of the through traffic longer.
    adapt_speed: bool = False
    # Share of its acceleration with which a vehicle is expected to clear a zone. Half of it
    # (MO_HINH_QUAY_DAU.md, eqs. 26-28) overestimates the time of a vehicle that starts from
    # rest by a second or more: it refuses gaps it could take, and those who let it pass
    # wait longer than they have to. The calibrated model uses the whole (23/12/2026).
    leave_accel_share: float = 0.5
    adapt_decel: float = 4.0
    same_arm_cross: bool = True      # order a left turner and a through vehicle of one approach
                                     # whose paths cross past the stop line
    queue_in_loops: bool = True      # queues and diverging leaders are fixed relations in every step
                                     # of the loop procedures, not only when claims are given back
    squeeze_after: float = 8.0
    # A leftover held this long after 2 * squeeze_after keeps new-phase
    # vehicles from slipping ahead of it (see ``_starving``).
    starve_window: float = 20.0
    # Gap acceptance of left turners against a green through stream.
    # "logit": binary logit of Vu & Shimizu (2010), Table 1, separate for
    # motorcycle and car leaders, one random draw per (left turner, through
    # vehicle) gap event. "sumo": deterministic time gap + impatience (the
    # model before 16/11/2026).
    gap_model: str = "logit"
    # A U-turn that has not entered any of its conflict zones waits before the
    # first one until it can take them all (29/11/2026, see ``decide``).
    # False: it claims zones one by one like a left turner (creeping).
    uturn_whole_path: bool = True
    # Riders slip past a standing body (21/12/2026, "lach"): a motorbike is
    # not held by a car or rider that has stood for ``slip_after`` s (or is
    # stalled) when its own path, inside the shared zones, keeps
    # ``slip_margin`` m clear of that body extended ``slip_reach`` m ahead.
    # Off by default.
    slip_standing: bool = False
    clearing_rule: bool = True
    # > 0: a leftover has absolute priority only over vehicles whose signal
    # turned green less than this many seconds ago (a new phase). Against a
    # movement green for longer (SE through while the NW left turners clear
    # their red) the ordinary pair rules apply (21/12/2026).
    clearing_new_window: float = 0.0
    slip_margin: float = 0.3
    slip_reach: float = 2.0
    slip_after: float = 1.0
    # V = b_tg * TG + b_ewt * EWT + b_mc * MC1 + b_v1 * V1 + const
    logit_moto: tuple = (2.449, -0.045, 0.198, 0.0, -2.257)
    logit_car: tuple = (2.887, 0.127, 0.0, 0.165, -4.225)
    # A gap that makes the through vehicle brake is taken only if it can stop
    # before the zone at this share of its emergency deceleration.
    logit_force_decel_share: float = 0.6
    # Before the decision point (comfortable stopping distance + margin) a
    # left turner only goes on when every driver would accept the gap.
    logit_far_gap: float = 3.0
    # Before its decision point, a left turner still on its approach is not
    # held for a through vehicle that could stop at the zone with its
    # comfortable deceleration: nothing is decided yet, it keeps driving
    # and asks again each tick; at the decision point the logit decides.
    # Holding it there (it went on only if the gap was >= 3 s and the
    # through vehicle need not slow at all) made it, and the platoon behind
    # it, brake for a vehicle far away that could easily have braked
    # (26/11/2026: about half of these holds at 3000 veh/h).
    logit_approach_open: bool = True
    decision_margin: float = 2.0
    # Lateral evasion of a through vehicle facing a crossing left turner:
    # "cut tail" (pass behind it) or "run in front" (pass ahead of it) by a
    # sideways move inside the junction. Propensity per gap event of a
    # straight-go group leader (Vu & Shimizu 2010, Fig. 6: motorcycle leaders
    # 20 % cut tail + 5 % run in front, car leaders 5 % + 2 %). The direction
    # is the target band needing the smallest deviation that lets the
    # vehicle go on without stopping (Trinh et al. 2018, Eq. 3). Heading
    # limits: motorcycles may steer within the +-30 deg direction fan of
    # Trinh et al. (2018); cars keep the +-0.2 rad cone of Kanagaraj &
    # Treiber (2018).
    evade: bool = True
    # Willingness per gap event of a straight-go group leader (independent
    # draws). The realised shares are lower: the manoeuvre must also be
    # possible (room, timing, heading cone). Calibrated 30/11/2026 so the
    # realised shares match Vu & Shimizu (2010): motorcycle leaders cut the
    # tail at 16-25 % and run in front at 0-8 % (seeds 1-3, 500 s).
    evade_cut_moto: float = 0.45
    evade_front_moto: float = 0.14
    evade_cut_car: float = 0.35
    evade_front_car: float = 0.08
    # Heavy vehicles (trucks, buses) hold their path: the observations above
    # cover motorcycle and car leaders only.
    evade_cut_heavy: float = 0.0
    evade_front_heavy: float = 0.0
    # Run in front forces the left turner to give way: only if it has not
    # committed yet and can stop with this share of its maximum braking.
    evade_force_decel_share: float = 0.5
    lateral_cone_moto: float = 0.5236
    lateral_cone_car: float = 0.2
    evade_max_sublanes: int = 3
    evade_min_speed: float = 1.0
    evade_leader_gap: float = 4.0
    # True: every through rider that brakes for a crossing vehicle may steer around it,
    # not only the first of a bunch (the propensities are per rider and crossing
    # vehicle; ``evade_leader_gap`` is then 1 m).
    evade_followers: bool = False
    evade_pet: float = 0.5
    # Overtaking inside the junction (23/12/2026): a rider going straight that is
    # held by a slower vehicle of its own stream moves to a freer band of its
    # connector, by the lane-change rule of the approaches, if every crossing
    # vehicle still lets it pass there without a stop (``_overtake``).
    # ``overtake_left``: riders turning left too.
    overtake: bool = False
    overtake_left: bool = False
    # U-turn decision of MO_HINH_QUAY_DAU.md sections 6-11 (30/11/2026): one
    # personal draw U_i per driver, effective waiting time, the "can go" floor
    # b_req <= uturn_safe_decel. False keeps the rule of the first phase.
    uturn_gap_v2: bool = True
    uturn_safe_decel: float = 3.0
    uturn_ewt_max: float = 40.0
    # U-turn phase 2, creeping (04/12/2026, MO_HINH_QUAY_DAU.md 11.3 and
    # docs/KE_HOACH_QUAY_DAU.md item 1). Instead of the stop-line wait line and
    # the whole-path rule (which kept off-median cars at the line through whole
    # green phases), a U-turner may hold only before the same-arm left-turn
    # corridor or with its tail clear of it (front >= H1 = left_end + length +
    # ``uturn_hold_margin``). It goes when it can take every zone up to H1, takes
    # the zones beyond zone by zone, and after standing ``uturn_force_after``
    # seconds at its hold point forces the through vehicles that can still
    # brake (lan dong). False: the rule before 04/12/2026, bit for bit.
    uturn_creep: bool = True
    uturn_hold_margin: float = 0.3
    uturn_force_after: float = 3.0
    # Experimental, off (not part of the spec): the patience rule also gives
    # way to a right turner that has not committed and can still brake.
    uturn_force_right: bool = False
    # Experimental, off: the early commit (C_A) also fires once the front of a
    # creeping U-turner is past the start of the left-turn corridor, where it
    # may not stand, not only when it can no longer stop comfortably.
    uturn_commit_entry: bool = False
    # U-turn target lane (04/12/2026, MO_HINH_QUAY_DAU.md 4.5). A U-turner that
    # stands at its first hold point (``can_hold``) on green and has been held
    # ``uturn_retarget_after`` seconds since it got there or since its last
    # retarget asks the simulator for the next option nearer the median with the
    # same start lane (``SimulatorAdapter`` applies it, ``stats["uturn_retarget"]``
    # counts it). Needs ``uturn_creep``. False: the creeping rule alone, bit for bit.
    # Default False since 04/12/2026: with it on the swing connectors share the
    # left-turn corridor and the 7,180-tick probes got worse.
    uturn_retarget: bool = False
    uturn_retarget_after: float = 2.0
    # U-turner that creeps into the box and claims the lane (05/12/2026, user
    # request "nhich dan va xin lan", cf. the cooperative merging of Hidas 2005:
    # the merging driver asks, the other one yields if the deceleration it
    # needs is acceptable). Needs ``uturn_creep``. While its arm is plain green
    # (or once it is past its stop line) a U-turner no longer waits before the
    # same-arm left-turn corridor for the whole segment (all-or-nothing up to
    # H1, ``uturn_hold_margin``, ``uturn_force_after``): it takes the zones
    # one by one and stops ``min_gap`` before the first one it cannot take.
    # A zone blocked by the gap model (``gap``/``unsafe``) of a through vehicle
    # of the main stream, or by a right turner that has not committed, becomes
    # "forced" (the foe is given a stop point before the zone, the reverse-claim
    # machinery of the left turners) as soon as the front of the U-turner is
    # within ``uturn_claim_distance`` metres of it (of the first zone of the
    # run of zones it cannot clear one by one, ``_claim_origin``) and the foe
    # can still stop at ``logit_force_decel_share`` of its emergency
    # deceleration. Never claimed:
    # left turners, clearing or leftover vehicles, committed vehicles, other
    # minors, vehicles that cannot stop. While a zone ahead is blocked (decided,
    # not merely "approach") or taken by a claim, the speed of the U-turner is
    # capped at ``uturn_creep_speed`` m/s (``creep_caps``, read by the
    # simulator). False: the creeping rule of 04/12/2026, bit for bit.
    uturn_creep_claim: bool = False
    uturn_creep_speed: float = 1.0
    uturn_claim_distance: float = 2.0
    # Share of its emergency deceleration that a car (or longer vehicle) in a
    # U-turn may ask of the vehicle it claims a zone from; 0: the share of
    # everyone else, ``logit_force_decel_share``. In the video of 10/12/2026 the
    # U-turns of cars take twice as long as those of riders (medians 8.7 and
    # 12.4 s against 4.6 and 5.2 s): they wait for the through stream.
    uturn_car_decel_share: float = 0.0
    # Longer critical gap (s) of a car in a U-turn than of a car turning left.
    uturn_car_gap_shift: float = 0.0
    # Creeping into the same-arm left-turn corridor (05/12/2026, part of
    # ``uturn_creep_claim``). True: a U-turner enters a zone of that corridor
    # whenever the zone's verdict is "ok" (a claim counts), zone by zone.
    # False: it holds before the corridor (``_left_span``: its start minus
    # ``min_gap``, or the stop line when the corridor starts there) unless
    # every zone ahead of it can be taken now, so it goes through in one move.
    uturn_creep_into_left: bool = True
    # A left-turning motorbike that stands before (or just past) its stop line
    # with a standing or creeping U-turner of its arm in a zone of its path
    # does not wait for it (05/12/2026, part of ``uturn_creep_claim``; it does
    # nothing without it): it moves one or two sublanes sideways, inside the
    # left-turn corridor of its approach, to the nearest sublane that is free
    # of other bodies and whose left-turn path meets no zone with the body of
    # that U-turner (``SimulatorAdapter._left_shift``). Once per rider and
    # U-turner. Cars and heavy vehicles wait. False: today's behavior, bit for bit.
    # OFF by default (05/12/2026): on 4 seeds of 7180 ticks it made things worse
    # than the combined mode without it (passed 18201 vs 18355, long box stands
    # 146 vs 89, hard brakes 654 vs 564, worst left-block 58 s vs 26 s on seed 5
    # for 50 shifts), so it is an option: ``negotiation_params={"uturn_left_shift": True}``.
    uturn_left_shift: bool = False
    # Round 8 (07/12/2026), seed 6 (UI scenario, 3,000 veh/h). Two switches, each
    # False here so that a bare ``NegotiationParams()`` keeps the old behavior bit
    # for bit; ``LeVanLuongSimulator`` sets them (default True) like
    # ``uturn_creep_claim``.
    # ``apart_symmetric``: ``apart_in_plane`` no longer depends on the order of its
    # two arguments (SE U-turn car 1526 and left car 1646, tick 2626: side by side,
    # headings 60 degrees apart, each "behind" the other; (1526, 1646) gave False and
    # (1646, 1526) True, so the diverge rule froze 1526 behind 1646 although its path
    # turns away from it).
    apart_symmetric: bool = False
    # ``diverge_ring_release``: a wait ring through a ``diverge`` hold (a stop entry
    # and a PairDecision, never an edge, so ``_break_cycles`` and
    # ``_release_blocked_minor_claims`` do not see it) is detected at the end of
    # ``decide``; after ``squeeze_after`` s in the ring that hold is released for
    # the pair (seed 6, tick 2626 to 3208: 1526 held by 1646, 1646 body-blocked by
    # left car 1528, 1528 waiting for the NW through vehicles 1690/1724/1685 that
    # yield to 1526 in its zone: the box stood until ``jam_timeout`` deleted 1528).
    diverge_ring_release: bool = False
    # Round 9 (07/12/2026), seed 6 case 2: SE U-turn 2447 stood ~75 s with a free path
    # because the ``committed`` order made it yield to NW leftovers 3014 / 3161 / 3183,
    # which were body-blocked by SW right turners standing in the NW lanes (a vehicle that
    # cannot move was given priority over one that can). ``stalled_foe`` only covers the
    # case where exactly one of the two stands. Two switches, each False here (a bare
    # ``NegotiationParams()`` keeps the old behavior bit for bit); ``LeVanLuongSimulator``
    # sets them (default True).
    # ``blocked_holder`` ("yield only to a vehicle that can go"): when an order from a priority
    # rule (``committed``, ``stalled_foe``, ``mutual``, ``aged_priority``) gives priority to a
    # vehicle that is BLOCKED now (standing and either body-blocked by a standing vehicle or
    # behind a standing vehicle of another corridor that sits in a conflict zone ahead of it)
    # while the other one is not, the order is reversed (reason "blocked_holder"). The
    # concession is kept per pair on the next ticks, so the order does not flip while the
    # promoted vehicle moves, until: physics decides against it (``in_zone``,
    # ``both_in_zone``, ``cannot_stop`` in favour of the demoted one), ``blocked_holder_max`` s
    # have passed, the promoted vehicle is blocked while the demoted one is not, the
    # demoted one has been free for ``blocked_holder_free`` s in a row, or the pair is no
    # longer evaluated. Physical reasons are never reversed.
    blocked_holder: bool = False
    blocked_holder_max: float = 8.0
    blocked_holder_free: float = 2.0
    # ``inside_commit``: an uncommitted minor (left, right, U-turn) on the junction that stands
    # with its body inside a conflict zone of a through vehicle, which is not in that zone yet,
    # is committed this tick (as if it had passed its wait point): the through vehicle yields to
    # a body that is already in its way instead of the minor waiting for a gap.
    inside_commit: bool = False

    def __setstate__(self, state):
        # Older workers used the unbounded left queue and fixed through lanes.
        self.__dict__.update(state)
        self.__dict__.setdefault("uturn_gap_v2", False)
        self.__dict__.setdefault("uturn_safe_decel", 3.0)
        self.__dict__.setdefault("uturn_ewt_max", 40.0)
        self.__dict__.setdefault("left_row_width", 0)
        self.__dict__.setdefault("through_rows", False)
        self.__dict__.setdefault("group_claim_window", 0.0)
        self.__dict__.setdefault("left_keep_clear", False)
        self.__dict__.setdefault("claim_withdraw_after", -1.0)
        self.__dict__.setdefault("claim_clear_check", False)
        self.__dict__.setdefault("through_rows_wide", False)
        self.__dict__.setdefault("uturn_creep", False)
        self.__dict__.setdefault("uturn_hold_margin", 0.3)
        self.__dict__.setdefault("uturn_force_after", 3.0)
        self.__dict__.setdefault("uturn_force_right", False)
        self.__dict__.setdefault("uturn_commit_entry", False)
        self.__dict__.setdefault("merge_times", False)
        self.__dict__.setdefault("right_turns_force", True)
        self.__dict__.setdefault("uturn_retarget", False)
        self.__dict__.setdefault("uturn_retarget_after", 2.0)
        self.__dict__.setdefault("uturn_creep_claim", False)
        self.__dict__.setdefault("uturn_creep_speed", 1.0)
        self.__dict__.setdefault("uturn_claim_distance", 2.0)
        self.__dict__.setdefault("uturn_creep_into_left", True)
        self.__dict__.setdefault("uturn_left_shift", False)
        self.__dict__.setdefault("apart_symmetric", False)
        self.__dict__.setdefault("diverge_ring_release", False)
        self.__dict__.setdefault("blocked_holder", False)
        self.__dict__.setdefault("blocked_holder_max", 8.0)
        self.__dict__.setdefault("blocked_holder_free", 2.0)
        self.__dict__.setdefault("inside_commit", False)


def travel_time(distance, v0, accel, vmax):
    """Time to cover ``distance`` from ``v0`` accelerating at ``accel`` to ``vmax``."""
    if distance <= 0.0:
        return 0.0
    v0 = max(0.0, v0)
    vmax = max(vmax, v0, 0.1)
    if accel <= 1e-9 or v0 >= vmax:
        return distance / max(v0, 0.1)
    d_acc = (vmax * vmax - v0 * v0) / (2.0 * accel)
    if distance <= d_acc:
        return (-v0 + math.sqrt(v0 * v0 + 2.0 * accel * distance)) / accel
    return (vmax - v0) / accel + (distance - d_acc) / vmax


def follow_decel(D, vf, tau, tu, vu):
    """Smallest constant deceleration (after ``tau``) that keeps the follower's
    front behind D until ``tu`` and behind D + vu * (t - tu) afterwards."""
    if D < 0.0:
        return INF
    dv = vf - vu
    if dv > 0.0:
        room = D - vu * tu - dv * tau
        b2 = dv * dv / (2.0 * room) if room > 0.0 else INF
        if b2 < INF and tau + dv / b2 >= tu:
            return b2
        if tu <= tau:
            return INF
    if vf * tu <= D:
        return dv / (tu - tau) if dv > 0.0 else 0.0
    if tu <= tau:
        return INF
    b1 = 2.0 * (vf * tu - D) / (tu - tau) ** 2
    end_speed = vf - b1 * (tu - tau)
    if end_speed >= 0.0:
        return max(b1, dv / (tu - tau)) if end_speed > vu else b1
    return vf * vf / (2.0 * (D - vf * tau)) if D > vf * tau else INF


_M64 = (1 << 64) - 1


def splitmix64(x):
    """Steele, Lea & Flood (2014) mixer on a 64-bit integer."""
    z = (x + 0x9E3779B97F4A7C15) & _M64
    z = ((z ^ (z >> 30)) * 0xBF58476D1CE4E5B9) & _M64
    z = ((z ^ (z >> 27)) * 0x94D049BB133111EB) & _M64
    return z ^ (z >> 31)


def braking_arrival(distance, v0, decel):
    """Arrival time when braking at ``decel``; ``inf`` if the vehicle can stop."""
    if distance <= 0.0:
        return 0.0
    if decel <= 1e-9:
        return distance / max(v0, 0.1)
    disc = v0 * v0 - 2.0 * decel * distance
    if disc <= 0.0:
        return INF
    return (v0 - math.sqrt(disc)) / decel




@dataclass
class PairDecision:
    first: str
    second: str
    zone_second: Zone | None
    reason: str


@dataclass(frozen=True)
class _LeftTurnWait:
    exposure: tuple[float, float]
    leader: str | None = None
    leader_front: float = 0.0
    reassess_at: float = 0.0


class JunctionNegotiator:
    """SUMO-structured negotiation on sublane conflict zones.

    *Majors* (through/right on green) never wait for a gap: like SUMO's
    prioritised links they only react to vehicles that are physically in the
    way or that have already committed to crossing (SUMO link leaders).
    *Minors* (left turns on green, SUMO ``g`` links with an internal junction)
    claim the conflict zones of their path one by one, in path order, when
    :meth:`zone_verdict` (SUMO ``opened`` / ``blockedByFoe``) finds the zone
    takeable, and wait before the first zone they cannot take. Vehicles still inside the junction
    after their phase ended are committed and clear first.
    """

    def __init__(self, zone_map: ZoneMap, params: NegotiationParams | None = None):
        self.zones = zone_map
        self.p = params or NegotiationParams()
        self.stats = {k: 0 for k in (
            "in_zone", "both_in_zone", "cannot_stop", "committed", "natural",
            "mutual", "stalled_foe", "diverge", "seam_follow", "deadlock_break",
            "minor_wait", "minor_gap", "forced", "group", "major_patience", "committed_yields", "claimed", "clearing", "weave", "box_rule", "conceded",
            "cut_tail", "run_in_front", "swerve", "blocked_holder")}
        self.last_decisions: list[PairDecision] = []
        self.forced_events: list[tuple[float, str]] = []
        self._hard_held: dict[str, list] = {}
        self._prev_hard_held: set[str] = set()
        # Random stream id (the simulator seed) and gap events already accepted.
        self.seed = 0
        self._waiting_left: dict[str, _LeftTurnWait] = {}
        self._accepted: set[tuple[str, str]] = set()
        self._seen_gaps: set[tuple[str, str]] = set()
        # (minor vid, major vid): the minor gave way to a major that ran in
        # front of it with an evasive move (Vu & Shimizu strategy B1).
        self._conceded: set[tuple[str, str]] = set()
        # (left turner vid, through vid, TG, P(accept), accepted) per decision.
        self.gap_events: list[tuple] = []
        # The same records for U-turns (29/11/2026), kept apart so the left-turn
        # statistics compared with Vu & Shimizu are unchanged.
        self.uturn_gap_events: list[tuple] = []
        # EWT frozen when a U-turner's answer turned to "go" (MO_HINH 8.2), and
        # the value used by the last ``_uturn_path`` call.
        self._uturn_ewt: dict[str, float] = {}
        self._uturn_ewt_now = None
        # Creeping U-turns (04/12/2026): ``left_bands(arm)`` returns the movement
        # ids (sublane bands, motorbike and car) of the same-arm left-turn
        # corridor; set by SimulatorAdapter. None: no corridor is known, every
        # U-turner then creeps zone by zone from the start (no segment).
        self.left_bands: Callable[[str], Iterable[str]] | None = None
        self._left_spans: dict[tuple[str, str], tuple[float, float] | None] = {}
        # U-turners (vids) that ask for their next, nearer target this tick
        # (``NegotiationParams.uturn_retarget``); read by SimulatorAdapter.
        self.retarget_requests: set[str] = set()
        # Speed caps (m/s) of the U-turners that creep this tick, {vid: cap}
        # (``NegotiationParams.uturn_creep_claim``); read by SimulatorAdapter.
        self.creep_caps: dict[str, float] = {}
        # Claims a creeping U-turner holds (05/12/2026): (U-turner vid, foe vid)
        # pairs it claimed and keeps until its tail has cleared the zone, the
        # foe is in the zone, or it loses its green before the line.
        self._uturn_claims: set[tuple[str, str]] = set()
        # Concessions of ``NegotiationParams.blocked_holder`` (07/12/2026), per pair:
        # (smaller vid, larger vid) -> [promoted vid, time it was granted, ticks the
        # demoted vehicle has been free in a row].
        self._bh_conc: dict[tuple[str, str], list] = {}

    # Length (s) of a tick, set by ``SimulatorAdapter.step`` before ``decide``; read by
    # ``blocked_holder_free``. A class attribute, so pickled negotiators have it too.
    tick_length = 0.2
    # Context of the current ``decide`` call for ``blocked_holder`` (None outside it, and
    # always while the switch is off): a dict with ``agents``, ``speed`` (vid -> speed),
    # ``body`` (blocked vid -> blockers), ``cache``, ``now``, ``seen`` (pairs that
    # ``order_active`` evaluated this tick) and ``conc``.
    _bh_ctx = None

    # ------------------------------------------------------------ helpers
    @cython.annotation_typing(True)
    def impatience(self, ag: Agent):
        p = self.p
        if ag.wait_time >= p.green_priority_after:
            return p.impatience_max
        base = p.impatience_base_moto if ag.motorbike else p.impatience_base_car
        tti = p.time_to_impatience_moto if ag.motorbike else p.time_to_impatience_car
        growth = ag.wait_time / tti if tti > 0 else 0.0
        group = min(p.group_cap, p.group_gain * max(0, ag.group_size - 1))
        return max(0.0, min(p.impatience_max, base + growth + group))

    def timegap(self, ag):
        return self.p.timegap_moto if ag.motorbike else self.p.timegap_car

    def follow_gap(self, ag):
        return self.p.follow_gap_moto if ag.motorbike else self.p.follow_gap_car

    def max_yield(self, ag):
        return self.p.max_yield_moto if ag.motorbike else self.p.max_yield_car

    @staticmethod
    @cython.annotation_typing(True)
    def is_minor(ag: Agent):
        # Permissive right turns must yield at their merge conflict just as
        # left turns yield to opposing traffic. Signal permission alone does
        # not give the right turn priority over the through stream.
        # U-turns (29/11/2026) are minor too, below every other movement.
        return ag.arm_green and ag.turn in ("left", "right", "uturn")

    @staticmethod
    @cython.annotation_typing(True)
    def arrival(ag: Agent, z_in):
        return travel_time(z_in - ag.front, ag.speed, ag.accel, ag.desired)

    @cython.annotation_typing(True)
    def leave(self, ag: Agent, z_out):
        # Clearing time: ``leave_accel_share`` of its acceleration, plus body length.
        return travel_time(z_out - ag.back, ag.speed, self.p.leave_accel_share * ag.accel,
                           ag.desired)

    def gone(self, x: Agent, z_in, z_out, kind, gap):
        """Time until ``x`` no longer keeps another vehicle out of a zone: it has left it
        or, where the paths merge, its rear is ``gap`` m past the start of the common path
        and the other one can follow it (``merge_times``)."""
        if kind == "merge" and self.p.merge_times and z_in + gap < z_out:
            z_out = z_in + gap
        return self.leave(x, z_out)

    def goes_ahead(self, m: Agent, f: Agent, z: Zone, tf_in, margin):
        """Whether ``m`` can go through zone ``z`` (z.a_* on its path) ahead of ``f``, which
        arrives after ``tf_in`` s, without slowing it down: where the paths merge, ``f``
        does not catch up with it on the common path either."""
        if tf_in < self.gone(m, z.a_in, z.a_out, z.kind, f.min_gap) + margin:
            return False
        return (z.kind != "merge" or not self.p.merge_times or
                self.arrival(f, z.b_out) >= self.leave(m, z.a_out))

    @staticmethod
    @cython.annotation_typing(True)
    def can_stop(ag: Agent, z_in, decel=None):
        decel = ag.max_decel if decel is None else decel
        room = z_in - ag.min_gap - ag.front
        return ag.speed * ag.speed / (2.0 * max(decel, 0.1)) <= max(0.0, room) + 0.05

    @staticmethod
    @cython.annotation_typing(True)
    def laterally_apart(a: Agent, b: Agent, margin=0.15):
        """Bodies on the same connector (or about to be) that do not share a
        lateral band, now or while finishing a lateral move."""
        a_lo, a_hi = a.connector_span or (a.connector_shift, a.connector_shift)
        b_lo, b_hi = b.connector_span or (b.connector_shift, b.connector_shift)
        return max(a_lo - b_hi, b_lo - a_hi) >= a.half_width + b.half_width + margin

    @staticmethod
    @cython.annotation_typing(True)
    def apart_in_plane(a: Agent, b: Agent, margin=0.15, symmetric=False):
        """Sideways distance between the two centres, across the heading of
        the rear vehicle, exceeds both half widths.

        A long rigid body is tested at several points of its axis: a turning
        truck whose centre is already well to the side can still have its
        rear right beside a vehicle that follows it out of the same approach.

        ``symmetric`` (``NegotiationParams.apart_symmetric``, 07/12/2026): the
        rear vehicle used to be chosen from the sign of b's projection on a's
        heading alone, so the answer depended on the order of the arguments when
        each vehicle is "behind" the other (side by side with headings that
        differ, seed 6 tick 2626: 1526 and 1646, 1.84 m across 1646's heading
        against 3.62 m across 1526's). Per unit pair, with pa the position of b
        along a's heading and pb that of a along b's: a behind b in both frames
        or b behind a in both frames keep the old answer; side by side (neither
        is in front of the other) take the larger lateral offset; each in front
        of the other (facing) take the smaller one.
        """
        if a.xy is None or b.xy is None or a.heading is None or b.heading is None:
            return False
        units_a = a.units or ((a.xy[0], a.xy[1], a.heading[0], a.heading[1]),)
        units_b = b.units or ((b.xy[0], b.xy[1], b.heading[0], b.heading[1]),)
        need = a.half_width + b.half_width + margin
        for ax, ay, atx, aty in units_a:
            for bx, by, btx, bty in units_b:
                dx, dy = bx - ax, by - ay
                if symmetric:
                    pa = dx * atx + dy * aty
                    pb = -(dx * btx + dy * bty)
                    lat_a = abs(dx * aty - dy * atx)
                    lat_b = abs(dx * bty - dy * btx)
                    if pa >= 0.0 and pb < 0.0:
                        lat = lat_a
                    elif pa < 0.0 and pb >= 0.0:
                        lat = lat_b
                    elif pa < 0.0 and pb < 0.0:
                        lat = max(lat_a, lat_b)
                    else:
                        lat = min(lat_a, lat_b)
                    if lat < need:
                        return False
                    continue
                rear = (atx, aty) if dx * atx + dy * aty >= 0.0 else (btx, bty)
                if abs(dx * rear[1] - dy * rear[0]) < need:
                    return False
        return True

    @cython.annotation_typing(True)
    def clearing(self, ag: Agent):
        # ``clearing_rule`` False (probe, 21/12/2026): leftovers of a red
        # movement get no absolute priority; ordinary pair rules apply.
        return self.p.clearing_rule and ag.on_junction and not ag.arm_green

    def _starving(self, c: Agent):
        """A leftover held between 2 * ``squeeze_after`` and that plus
        ``starve_window`` s: no new-phase vehicle may slip ahead of it (weave
        and the box check treat it as not stuck), whatever holds it.

        Before, a leftover that was hard-held on the previous tick stayed
        "stuck" (weavers allowed ahead) for good. In a box where leftover
        left turners and opposing through leftovers hold each other, every
        new-phase vehicle that slipped in ahead re-blocked one of them, so
        the knot lasted as long as the new phase kept coming: a through
        leftover stood 57 s in the box (seed 42000303, demand x1.1,
        fixed plan, t = 1060-1117 s). With the inflow paused the leftovers
        sort themselves out; if one still cannot move after the window, the
        old rule applies again (weaving past a hard-held leftover), so a
        leftover that is truly stuck cannot hold the new phase for ever."""
        held = c.hold_time
        start = 2.0 * self.p.squeeze_after
        if held < start:
            return False
        if held < start + getattr(self.p, "starve_window", 20.0):
            return True
        return c.vid not in self._prev_hard_held

    @staticmethod
    @cython.annotation_typing(True)
    def idle(ag: Agent):
        return ag.speed < 0.5 and (ag.stalled or ag.hold_time > 0.0)

    @staticmethod
    @cython.annotation_typing(True)
    def in_zone(ag: Agent, z_in, z_out):
        return ag.front > z_in and ag.back < z_out

    # ------------------------------------------------------------ gap acceptance
    @cython.annotation_typing(True)
    def total_gap(self, m: Agent, f: Agent, z: Zone):
        """Vu & Shimizu (2010) total gap = longitudinal gap - lateral gap (s).

        Longitudinal gap: time the through vehicle needs to reach the conflict
        (its distance over its speed; accelerating from rest when slow).
        Lateral gap: time the left turner needs to cross and clear it.
        """
        dist = z.b_in - f.front
        if f.speed >= 2.0:
            longitudinal = max(0.0, dist) / f.speed
        else:
            longitudinal = self.arrival(f, z.b_in)
        return longitudinal - self.gone(m, z.a_in, z.a_out, z.kind, f.min_gap)

    def accept_probability(self, m: Agent, tg: float, ewt=None):
        """Logit probability (34) of accepting the gap ``tg``. ``ewt`` None:
        the time the vehicle has waited (left turns); U-turns pass (35)."""
        b_tg, b_ewt, b_mc, b_v1, const = (self.p.logit_moto if m.motorbike
                                          else self.p.logit_car)
        if self.p.uturn_car_gap_shift and m.turn == "uturn" and not m.motorbike:
            tg -= self.p.uturn_car_gap_shift
        v = (b_tg * tg + b_ewt * (m.wait_time if ewt is None else ewt) +
             b_mc * m.group_moto +
             b_v1 * m.speed + const)
        v = max(-60.0, min(60.0, v))
        return 1.0 / (1.0 + math.exp(-v))

    def _draw(self, a: str, b: str):
        """Uniform draw fixed per (driver, gap): independent of tick and of
        the process hash seed."""
        return zlib.crc32(f"{self.seed}:{a}:{b}".encode()) / 2.0 ** 32

    def _driver_draw(self, vid):
        """Personal uniform number U_i of driver ``vid`` (MO_HINH_QUAY_DAU.md
        section 4.4, formula 24): splitmix64 of (seed * golden + id) / 2^64,
        fixed for the whole life of the vehicle."""
        try:
            n = int(vid)
        except (TypeError, ValueError):
            n = zlib.crc32(str(vid).encode())
        x = (int(self.seed) * 0x9E3779B97F4A7C15 + n) & _M64
        return min(splitmix64(x) / 2.0 ** 64, 1.0 - 2.0 ** -53)

    # ------------------------------------------------------------ U-turn decision
    @staticmethod
    def path_distance(u: Agent, x2):
        """Physical metres from the front of ``u`` to connector coordinate
        ``x2`` (0 when ``x2`` is not ahead): the integral of the path scale
        chi (MO_HINH_QUAY_DAU.md section 7.2), 1 before the stop line and
        without a scale table."""
        x1 = u.front
        if x2 <= x1:
            return 0.0
        scale = u.path_scale
        if scale is None:
            return x2 - x1
        d = 0.0
        if x1 < 0.0:
            top = min(x2, 0.0)
            d += top - x1
            x1 = top
            if x2 <= 0.0:
                return d
        step, last = u.scale_step, len(scale) - 1
        while x1 < x2:
            i = min(last, int(x1 / step + 1e-9))
            x = min(x2, (i + 1) * step) if i < last else x2
            if x <= x1:
                x = x2
            d += scale[i] * (x - x1)
            x1 = x
        return d

    def _uturn_relation(self, u: Agent, f: Agent, z: Zone):
        """"cross", "same", "beside" or "swept" (MO_HINH_QUAY_DAU.md 2.10)."""
        for g in (u, f):
            span = g.connector_span
            if span is not None and span[1] - span[0] > 0.05:
                return "swept"  # a body moving sideways sweeps a band
        if z.kind != "merge":
            return "cross"
        key = (u.movement, f.movement)
        cache = self.__dict__.setdefault("_relation_cache", {})
        dist = cache.get(key)
        if dist is None:
            pu, pf = self.zones.sample(u.movement).points, self.zones.sample(f.movement).points
            d_end = float(np.hypot(*(pu[-1] - pf[-1])))
            d_min = float(np.sqrt(((pu[:, None, :] - pf[None, :, :]) ** 2).sum(-1).min()))
            dist = cache[key] = (d_end, d_min)
        need = u.half_width + f.half_width
        if dist[0] < need:
            return "same"
        if u.motorbike and f.motorbike and dist[1] >= need:
            return "beside"
        return "swept"

    def _uturn_times(self, u: Agent, f: Agent, z: Zone, rel):
        """(TG, t_f, b_req) of U-turner ``u`` against through vehicle ``f`` in
        zone ``z`` (formulas 26-28 and 39-43 of MO_HINH_QUAY_DAU.md)."""
        s_m = u.merge_s if u.merge_s >= 0.0 else z.a_out
        v_b = min(u.speed, u.desired)
        half_acc = self.p.leave_accel_share * u.accel
        if rel == "cross":
            d_u = self.path_distance(u, z.a_out) + u.length
        else:
            d_u = self.path_distance(u, s_m) + (u.length if rel == "swept" else 0.0)
        t_u = travel_time(d_u, v_b, half_acc, u.desired)
        if rel == "same":
            v_u = min(u.desired, math.sqrt(v_b * v_b + u.accel * self.path_distance(u, s_m)))
            b_ref = z.b_out - (z.a_out - s_m)
            b_obs = min(z.b_in, b_ref - u.length)
        else:
            v_u = f.speed
            b_ref = b_obs = z.b_in
        d_f = max(0.0, b_ref - f.front)
        t_f = (d_f / f.speed if f.speed >= 2.0 else
               travel_time(d_f, f.speed, f.accel, f.desired))
        tau_f = self.p.timegap_moto if f.motorbike else self.p.timegap_car
        b_req = follow_decel(b_obs - f.front - f.min_gap, f.speed, tau_f, t_u, v_u)
        return t_f - t_u, t_f, b_req

    def _platoon_length(self, f: Agent, agents):
        """L2: from the front of ``f`` to the back of the last through vehicle
        of its arm in the platoon behind it (consecutive bumper gaps <=
        ``group_gap``)."""
        behind = sorted((g for g in agents if g is not f and g.turn == "through" and
                         g.arm == f.arm and g.front < f.front), key=lambda g: -g.front)
        last_back = f.back
        for g in behind:
            if last_back - g.front > self.p.group_gap:
                break
            last_back = min(last_back, g.back)
        return f.front - last_back

    def _left_span(self, m: Agent):
        """(first, last) coordinate on the path of ``m`` of the zones it shares
        with the paths of the same-arm left-turn corridor, or None (04/12/2026,
        MO_HINH_QUAY_DAU.md 11.3).

        STATIC: every sublane of the corridor, motorbike and car bands, whether
        or not a left turner is there now, so the hold positions of a U-turner
        do not depend on who happens to be waiting. ``last`` is ``left_end``:
        a body whose back is past it is clear of the corridor. Cached per
        movement id (a pure function of the geometry)."""
        cache = self.__dict__.setdefault("_left_spans", {})
        key = (m.arm, m.movement)
        span = cache.get(key, False)
        if span is False:
            bands = getattr(self, "left_bands", None)
            lo, hi = INF, -INF
            for band in (bands(m.arm) if bands is not None else ()):
                for z in self.zones.zones(m.movement, band):
                    lo, hi = min(lo, z.a_in), max(hi, z.a_out)
            span = cache[key] = (lo, hi) if hi > -INF else None
        return span

    @staticmethod
    def _claim_origin(m, q, ahead):
        """Where the run of zones that ends at ``q`` begins (coordinate on the
        path of ``m``), for the claim distance of ``uturn_creep_claim``
        (05/12/2026). Zone ``z`` ahead belongs to the run when ``m`` cannot
        clear it before it stands ``min_gap`` before the next zone: it would
        stand inside ``z`` (the rule of ``claim_clear_check``), so it holds
        its wait point before the first zone of the run, and that is where it
        asks for the lane. A single zone is its own run: ``q.a_in``."""
        start = q.a_in
        reach = m.length + m.min_gap
        moved = True
        while moved:
            moved = False
            for z in ahead:
                if z.a_in < start and z.a_out + reach > start:
                    start = z.a_in
                    moved = True
        return start

    def _holds_claim(self, m, f, q, held):
        """The claim of ``m`` on ``f`` that it holds from an earlier tick still
        stands on zone ``q`` (``uturn_creep_claim``, 05/12/2026): until the foe
        is in the zone, or can no longer stop even at its emergency
        deceleration. (The claim ends elsewhere when the tail of ``m`` has
        cleared the zone: the zone is then no longer in ``items``.)"""
        return ((m.vid, f.vid) in held and not self.in_zone(f, q.b_in, q.b_out) and
                self.can_stop(f, q.b_in))

    def _claims(self, m, f, q, mode, in_path, ahead, asking, plain_green):
        """May ``m`` claim zone ``q`` from ``f`` now (new claim, 05/12/2026)?

        A through vehicle blocked by the gap model alone (``mode`` gap or
        unsafe, in the U-turn path) and within ``uturn_claim_distance`` of the
        first zone of its run: the foe can still stop at
        ``logit_force_decel_share`` (cars: ``uturn_car_decel_share``) of its
        emergency deceleration. A right
        turner that has not committed (``uturn_yield``): while ``m`` is at the
        head on plain green (``asking``) it can stop at its comfortable
        deceleration, from any distance; on a yellow "go" the first rule
        applies to it. Never a foe in the zone."""
        if self.in_zone(f, q.b_in, q.b_out):
            return False
        p = self.p
        share = ((0.0 if m.motorbike else p.uturn_car_decel_share) or
                 p.logit_force_decel_share)
        if mode in ("gap", "unsafe"):
            return (in_path and
                    self._claim_origin(m, q, ahead) - m.front <= p.uturn_claim_distance and
                    self.can_stop(f, q.b_in, share * f.max_decel))
        if mode == "uturn_yield" and f.turn == "right" and f.commit_time is None:
            if plain_green:
                return asking and self.can_stop(f, q.b_in, f.decel)
            return (self._claim_origin(m, q, ahead) - m.front <= p.uturn_claim_distance and
                    self.can_stop(f, q.b_in, share * f.max_decel))
        return False

    def _uturn_clear_time(self, m):
        """Conservative time for ``m`` to clear its whole U-turn path from its
        state: the path left plus its own length, accelerating at its accel up
        to its curve cap (``desired``). 0 without a path table."""
        scale = m.path_scale
        if scale is None:
            return 0.0
        end = (len(scale) - 1) * m.scale_step
        return travel_time(self.path_distance(m, end) + m.length, m.speed,
                           m.accel, m.desired)

    def _uturn_path(self, m: Agent, items, leader, first_over, agents, z_hold=INF):
        """Verdicts of U-turner ``m`` for the main-stream foes (group C of
        MO_HINH_QUAY_DAU.md section 6) among ``items``: {index in items:
        (verdict, mode)}. Pairs of other groups are left to ``zone_verdict``.
        Sets ``self._uturn_ewt_now`` to the EWT used for the draw (None when
        no draw was made)."""
        p = self.p
        self._uturn_ewt_now = None
        out = {}
        rest = []        # (index, zone, foe) the foes that are coming
        # Z_1: first zone ahead among ALL items (MO_HINH 11.1), unfiltered.
        z1 = min((q.a_in for q, _ in items if not self.in_zone(m, q.a_in, q.a_out)),
                 default=INF)
        if z_hold < INF:
            # Creeping U-turn that can still hold before the corridor: the
            # first point it keeps clear is the start of the same-arm left-turn
            # corridor (it decides there, as it did at the wait line).
            z1 = min(z1, z_hold)
        elif p.uturn_whole_path and not p.uturn_creep and m.front < m.uturn_wait_line:
            z1 = min(z1, m.uturn_wait_line)
        for i, (q, f) in enumerate(items):
            if self.in_zone(m, q.a_in, q.a_out):
                continue
            if (self.gone(f, q.b_in, q.b_out, q.kind, m.min_gap) + self.follow_gap(m) <=
                    self.arrival(m, q.a_in)):
                continue  # m goes behind f (30): not an opponent
            if not (f.arm_green and not self.is_minor(f) and f.commit_time is None
                    and not self.in_zone(f, q.b_in, q.b_out)
                    and (m.vid, f.vid) not in self._conceded):
                continue
            if f.stalled or (f.speed < 0.5 and
                             any(first is not m for first in self._hard_held.get(f.vid, ()))):
                out[i] = ("ok", "forced")  # f is not coming now (group D)
                continue
            if f.speed < 0.5 and f.hold_time > 0.0:
                reclaim = p.reclaim_after_moto if f.motorbike else p.reclaim_after_car
                if f.hold_time >= reclaim:
                    self.stats["major_patience"] += 1
                    out[i] = ("block", "reclaim")  # group E
                    continue
            rest.append((i, q, f))
        if not rest:
            return out
        rows = []  # (index, zone, foe, TG, t_f, b_req)
        for i, q, f in rest:
            tg, t_f, b_req = self._uturn_times(m, f, q, self._uturn_relation(m, f, q))
            rows.append((i, q, f, tg, t_f, b_req))
        decision_dist = (m.speed * m.speed / (2.0 * max(m.decel, 0.1)) +
                         m.min_gap + p.decision_margin)
        if z1 - m.front > decision_dist:
            # Before the decision point (section 11.2): nothing is decided.
            for i, q, f, tg, _, _ in rows:
                clear_ahead = self.goes_ahead(m, f, q, self.arrival(f, q.b_in), self.timegap(m))
                if tg >= p.logit_far_gap and clear_ahead:
                    out[i] = ("ok", "ahead")
                elif (p.logit_approach_open and not m.on_junction and
                        self.can_stop(f, q.b_in, f.decel)):
                    out[i] = ("ok", "approach_open")
                else:
                    out[i] = ("block", "approach")
            return out
        candidates = []
        for row in rows:
            i, q, f, tg, t_f, b_req = row
            if self.held_before(f, q.b_in, but=m.vid) and self.can_stop(f, q.b_in, f.decel):
                out[i] = ("ok", "forced")
                self.stats["held_foe"] = self.stats.get("held_foe", 0) + 1
            elif b_req > p.uturn_safe_decel:
                out[i] = ("block", "unsafe")  # the floor (38)
            elif leader is not None and any(g is leader for g in first_over.get(f.vid, ())):
                out[i] = ("ok", "group")  # follows its group leader (8.4)
            else:
                candidates.append(row)
        if candidates:
            i, q, f, tg, t_f, _ = min(candidates, key=lambda r: (r[3], r[0]))
            frozen = self._uturn_ewt.get(m.vid)
            if frozen is not None and m.speed >= 0.1:
                ewt = frozen
            else:
                ewt = min(p.uturn_ewt_max, m.wait_time + t_f +
                          self._platoon_length(f, agents) / max(f.speed, 2.0))
            self._uturn_ewt_now = ewt
            prob = self.accept_probability(m, tg, ewt)
            accepted = self._driver_draw(m.vid) < prob
            key = (m.vid, f.vid)
            if key not in self._seen_gaps:
                self._seen_gaps.add(key)
                self.uturn_gap_events.append((m.vid, f.vid, tg, prob, accepted, m.motorbike))
            if not accepted:
                out[i] = ("block", "gap")
        for i, q, f, tg, t_f, b_req in candidates:
            if i not in out:
                out[i] = ("ok", "ahead") if b_req == 0.0 else ("ok", "forced")
        return out

    def logit_verdict(self, m: Agent, f: Agent, z: Zone, leader, first_over,
                      tm_in, tm_out, tf_in):
        """Left turner or U-turner ``m`` against green through vehicle ``f``
        (Vu & Shimizu 2010; U-turns use the same model, an assumption)."""
        if f.stalled or (f.speed < 0.5 and
                         any(first is not m for first in self._hard_held.get(f.vid, ()))):
            return "ok", "forced"  # f is not coming now
        clear_ahead = self.goes_ahead(m, f, z, tf_in, self.timegap(m))
        can_brake = self.can_stop(f, z.b_in, self.p.logit_force_decel_share * f.max_decel)
        if m.vid in getattr(self, "_group_go", ()) and (clear_ahead or can_brake):
            # The group already holds the gap: f brakes for all of it, and
            # waits for it (no reclaim) while the claim lasts.
            self.stats["group_claim"] = self.stats.get("group_claim", 0) + 1
            return "ok", "group"
        if f.speed < 0.5 and f.hold_time > 0.0:
            reclaim = self.p.reclaim_after_moto if f.motorbike else self.p.reclaim_after_car
            if f.hold_time >= reclaim:
                self.stats["major_patience"] += 1
                return "block", "reclaim"
        if (leader is not None and any(g is leader for g in first_over.get(f.vid, ()))
                and (clear_ahead or can_brake)):
            # Assumption 1 of Vu & Shimizu: the group follows its leader.
            return "ok", "group"
        tg = self.total_gap(m, f, z)
        key = (m.vid, f.vid)
        if key not in self._accepted or m.turn == "uturn":
            # A U-turner does not remember an accepted gap: it is judged again
            # every tick with the same draw (MO_HINH_QUAY_DAU.md section 11.3).
            decision_dist = (m.speed * m.speed / (2.0 * max(m.decel, 0.1)) +
                             m.min_gap + self.p.decision_margin)
            # (``_stream_edge``: it crosses the whole stream or waits before it, so it
            # decides on all the zones of the stream at the first one.)
            if min(z.a_in, self.__dict__.get("_stream_edge", INF)) - m.front > decision_dist:
                # Not yet at the decision point.
                if tg >= self.p.logit_far_gap and clear_ahead:
                    return "ok", "ahead"
                if (self.p.logit_approach_open and not m.on_junction and
                        self.can_stop(f, z.b_in, f.decel)):
                    # Undecided: no stop for m, no claim on f.
                    return "ok", "approach_open"
                return "block", "approach"
            if self.held_before(f, z.b_in, but=m.vid) and self.can_stop(f, z.b_in, f.decel):
                self.stats["held_foe"] = self.stats.get("held_foe", 0) + 1
                self._accepted.add(key)
                return "ok", "ahead" if clear_ahead else "forced"
            p = self.accept_probability(m, tg)
            accepted = (self._driver_draw(m.vid) if self.p.consistent_drivers
                        else self._draw(m.vid, f.vid)) < p
            if key not in self._seen_gaps:
                # One record per gap event (the first decision), as observed
                # in the field; later re-evaluations use the same draw.
                self._seen_gaps.add(key)
                (self.uturn_gap_events if m.turn == "uturn" else self.gap_events).append(
                    (m.vid, f.vid, tg, p, accepted, m.motorbike))
            if not accepted:
                return "block", "gap"
            self._accepted.add(key)  # not read back for a U-turner
        if clear_ahead:
            return "ok", "ahead"
        if can_brake:
            return "ok", "forced"
        return "block", "cannot_stop"

    def _crossing(self, a: Agent, b: Agent):
        """Zones (seen from ``a``) in which the paths of a left turner and of a through
        vehicle of one approach cross, None if they are another pair or do not cross.
        They cross if the left turner starts on the right of the other. The bands have
        5 cm of margin: the two start side by side."""
        if a.turn == "left" and b.turn == "through":
            left, through = a.movement, b.movement
        elif a.turn == "through" and b.turn == "left":
            left, through = b.movement, a.movement
        else:
            return None
        known = self.__dict__.setdefault("_cross_known", {})
        crosses = known.get((left, through))
        if crosses is None:
            p, q = self.zones.sample(left).points, self.zones.sample(through).points
            tx, ty = q[1] - q[0]
            norm = math.hypot(tx, ty) or 1.0
            crosses = bool(((p[0][0] - q[0][0]) * ty - (p[0][1] - q[0][1]) * tx) / norm > 0.4)
            if len(known) >= 50000:
                known.clear()
            known[(left, through)] = crosses
        if not crosses:
            return None
        zones = self.__dict__.get("_cross_zones")
        if zones is None:
            zones = self._cross_zones = type(self.zones)(
                self.zones.sampler, 0.05, self.zones.split_gap, 0.05)
        return zones.zones(a.movement, b.movement)

    def _closing_in(self, a: Agent, b: Agent):
        """Whether a left turner and a through vehicle of one approach, apart now, are side
        by side and too close within the next 1.5 s at their present speeds (22/12/2026: a
        left turner beside a through rider was held when the two already touched)."""
        if (not self.p.same_arm_cross or not (a.on_junction or b.on_junction) or
                {a.turn, b.turn} != {"left", "through"}):
            return False
        need = a.half_width + b.half_width + 0.05
        reach = (a.length + b.length) / 2.0 + 0.2
        pa, pb = self.zones.sample(a.movement), self.zones.sample(b.movement)
        for t in (0.5, 1.0, 1.5):
            pose = []
            for ag, smp in ((a, pa), (b, pb)):
                s = ag.front - ag.length / 2.0 + ag.speed * t
                k = int(np.searchsorted(smp.s, s))
                if k < 1 or k >= len(smp.s):
                    break                     # still before the line, or gone
                p, q = smp.points[k - 1], smp.points[k]
                w = (s - smp.s[k - 1]) / max(1e-9, smp.s[k] - smp.s[k - 1])
                ux, uy = q[0] - p[0], q[1] - p[1]
                norm = math.hypot(ux, uy) or 1.0
                pose.append((p[0] + w * ux, p[1] + w * uy, ux / norm, uy / norm))
            if len(pose) < 2:
                continue
            (ax, ay, tx, ty), (bx, by, ux, uy) = pose
            dx, dy = bx - ax, by - ay
            if (min(abs(dx * ty - dy * tx), abs(dx * uy - dy * ux)) < need and
                    max(abs(dx * tx + dy * ty), abs(dx * ux + dy * uy)) < reach):
                return True
        return False

    def _passing_speed(self, u: Agent, target, t):
        """Speed at which ``u`` reaches ``target`` after ``t`` s if it brakes evenly from now
        on: the zone is free then and it passes without stopping. 0 if it has to stop, or
        could not stop there any more at ``adapt_decel`` should the other one stop."""
        room = target - u.front
        if room <= 0.0 or t <= 0.0 or u.speed * u.speed > 2.0 * self.p.adapt_decel * room:
            return 0.0
        return max(0.0, min(u.speed, 2.0 * room / t - u.speed))

    def _behind_body(self, u: Agent, x: Agent, lo, hi):
        """``(s, c)``: the path coordinate of ``u`` between ``lo`` and ``hi`` at which its
        band first meets the body of ``x`` as it stands now (INF: it does not; None: the
        pose of ``x`` is unknown), and the cosine of the angle between that body and the
        path there (0 or more)."""
        if x.xy is None or x.heading is None:
            return None, 1.0
        smp = self.zones.sample(u.movement)
        first = int(np.searchsorted(smp.s, lo - 1e-9))
        last = int(np.searchsorted(smp.s, hi + 1e-9, side="right"))
        if last <= first:
            return INF, 1.0
        points = smp.points[first:last]
        if x.units is None:
            boxes, half = ((x.xy[0], x.xy[1], x.heading[0], x.heading[1]),), x.length / 2.0
        else:                                 # quarter points of a long rigid body
            boxes, half = x.units, x.length / 4.0
        reach = u.half_width + 0.1
        hit = -1
        for cx, cy, tx, ty in boxes:
            dx, dy = points[:, 0] - cx, points[:, 1] - cy
            near = np.flatnonzero((np.abs(dx * tx + dy * ty) <= half + reach) &
                                  (np.abs(dy * tx - dx * ty) <= x.half_width + reach))
            if near.size and (hit < 0 or near[0] < hit):
                hit = int(near[0])
        if hit < 0:
            return INF, 1.0
        k = min(hit, len(points) - 2)
        if k < 0:
            return float(smp.s[first + hit]), 1.0
        px, py = points[k + 1] - points[k]
        norm = math.hypot(px, py) or 1.0
        return (float(smp.s[first + hit]),
                max(0.0, float(px * x.heading[0] + py * x.heading[1]) / norm))

    # ------------------------------------------------------------ pair order
    def order_active(self, a: Agent, b: Agent, z: Zone):
        """Order two *active* vehicles (majors or committed) on zone ``z``.

        Returns ``(first, second, reason)``. With ``NegotiationParams.blocked_holder``,
        called from :meth:`decide`, an order from a priority rule that favours a blocked
        vehicle over one that can go is reversed (reason "blocked_holder"), and the
        reversal is kept for the pair on the next ticks until one of the drop rules.
        """
        first, second, reason = self._order_active_base(a, b, z)
        touched = self.__dict__.get("_contacts")
        if (touched and reason == "both_in_zone" and (first.vid, second.vid) in touched and
                (second.vid, first.vid) not in touched and not second.stalled and
                not self.held_before(second, second.front + 1.0, but=first.vid)):
            self.stats["contact_first"] = self.stats.get("contact_first", 0) + 1
            return second, first, reason
        ctx = self._bh_ctx
        if ctx is None or not self.p.blocked_holder:
            return first, second, reason
        p = self.p
        now = ctx["now"]
        conc = ctx["conc"]
        key = (a.vid, b.vid) if a.vid < b.vid else (b.vid, a.vid)
        ctx["seen"].add(key)
        applied = False
        c = conc.get(key)   # [promoted vid, time granted, ticks the demoted vehicle was free in a row]
        if c is not None:
            y = a if a.vid == c[0] else b      # promoted
            x = b if y is a else a             # demoted
            drop = None
            if reason in ("in_zone", "both_in_zone", "cannot_stop"):
                if first is x:
                    drop = "phys"
                else:
                    applied = True   # physics agrees with the concession: keep it, physics decides
            elif now - c[1] > p.blocked_holder_max + 1e-6:
                drop = "timeout"
            elif self._bh_blocked(y) and not self._bh_blocked(x):
                drop = "promoted_blocked"
            if not applied:
                if not self._bh_blocked(x):
                    c[2] += 1
                    if drop is None and c[2] >= ctx["free_ticks"]:
                        drop = "x_free"
                else:
                    c[2] = 0
            if drop:
                del conc[key]
                name = "blocked_holder_drop_" + drop
                self.stats[name] = self.stats.get(name, 0) + 1
            elif not applied:
                return y, x, "blocked_holder"
        if not applied and reason in ("committed", "stalled_foe", "mutual", "aged_priority"):
            if self._bh_blocked(first) and not self._bh_blocked(second):
                conc[key] = [second.vid, now, 0]
                self.stats["blocked_holder_new"] = self.stats.get("blocked_holder_new", 0) + 1
                return second, first, "blocked_holder"
        return first, second, reason

    def _bh_begin(self, agents, now, body_blocks):
        """Set the per-tick context of ``blocked_holder`` (see ``_bh_ctx``)."""
        body = {}
        for blocked_vid, blocker_vid in body_blocks:
            body.setdefault(blocked_vid, []).append(blocker_vid)
        self._bh_ctx = {
            "agents": agents,
            "speed": {ag.vid: ag.speed for ag in agents},
            "body": body,
            "cache": {},
            "now": now,
            "seen": set(),
            "conc": self.__dict__.setdefault("_bh_conc", {}),
            "free_ticks": max(1, int(round(self.p.blocked_holder_free / self.tick_length))),
        }

    def _bh_blocked(self, x: Agent):
        """BLOCKED(x), current tick: ``x`` stands and cannot go because of a standing vehicle.

        Either a vehicle that body-blocks it (``body_blocks`` of this ``decide`` call, a
        blocker of unknown speed does not count), or a standing vehicle of another
        corridor whose body is in a conflict zone of ``x``'s path that ``x`` has not
        entered yet, or that both are in and the other one is further through. A zone of
        a same-arm ``diverge`` (car following, handled by its own branch) is ignored.
        """
        ctx = self._bh_ctx
        cache = ctx["cache"]
        got = cache.get(x.vid)
        if got is not None:
            return got
        res = False
        if x.speed < 0.5:
            speed = ctx["speed"]
            for k in ctx["body"].get(x.vid, ()):
                if speed.get(k, 9.0) < 0.5:
                    res = True
                    break
            if not res:
                zones = self.zones.zones
                in_zone = self.in_zone
                for h in ctx["agents"]:
                    if h is x or h.passive or h.speed >= 0.5 or h.corridor == x.corridor:
                        continue
                    for z in zones(x.movement, h.movement):
                        if x.back >= z.a_out or h.back >= z.b_out:
                            continue
                        if z.kind == "diverge" and x.arm == h.arm:
                            continue
                        if not in_zone(h, z.b_in, z.b_out):
                            continue
                        if not in_zone(x, z.a_in, z.a_out):
                            res = True
                            break
                        px = (x.front - z.a_in) / max(0.1, z.a_out - z.a_in + x.length)
                        ph = (h.front - z.b_in) / max(0.1, z.b_out - z.b_in + h.length)
                        if ph > px:
                            res = True
                            break
                    if res:
                        break
        cache[x.vid] = res
        return res

    def _inside_commit(self, agents, now):
        """``NegotiationParams.inside_commit``: commit the standing minors that sit in a through zone.

        A minor (left, right, U-turn) on the junction, not committed, standing, whose body
        is in a conflict zone of a through vehicle's path that the through vehicle is not in
        yet, gets ``commit_time = now``. Returns the vids (the caller reports them as commits).
        """
        in_zone = self.in_zone
        zones = self.zones.zones
        committed = []
        for m in agents:
            if (m.passive or m.turn not in ("left", "right", "uturn") or not m.on_junction or
                    m.commit_time is not None or m.speed >= 0.5):
                continue
            hit = False
            for f in agents:
                # (22/12/2026) Not of its own arm: a car that stood at the line of its
                # own through stream got priority over the opposing one 15 m further on.
                if f is m or f.turn != "through" or f.passive or f.arm == m.arm:
                    continue
                for q in zones(m.movement, f.movement):
                    if m.back >= q.a_out or f.back >= q.b_out:
                        continue
                    if in_zone(m, q.a_in, q.a_out) and not in_zone(f, q.b_in, q.b_out):
                        hit = True
                        break
                if hit:
                    break
            if hit:
                m.commit_time = now
                committed.append(m.vid)
        if committed:
            self.stats["inside_commit"] = self.stats.get("inside_commit", 0) + len(committed)
        return committed

    def _order_active_base(self, a: Agent, b: Agent, z: Zone):
        """The order of two *active* vehicles on zone ``z`` from physics and priority rules."""
        a_in_z = self.in_zone(a, z.a_in, z.a_out)
        b_in_z = self.in_zone(b, z.b_in, z.b_out)
        if a_in_z != b_in_z:
            return (a, b, "in_zone") if a_in_z else (b, a, "in_zone")
        if a_in_z and b_in_z:
            pa = (a.front - z.a_in) / max(0.1, z.a_out - z.a_in + a.length)
            pb = (b.front - z.b_in) / max(0.1, z.b_out - z.b_in + b.length)
            return (a, b, "both_in_zone") if pa >= pb else (b, a, "both_in_zone")
        if self.p.idle_rule:
            idle_a, idle_b = self.idle(a), self.idle(b)
        else:
            idle_a, idle_b = a.stalled, b.stalled
        if idle_a != idle_b:
            # A stopped vehicle that is held (by its own leader or by another
            # conflict) will not pass now and must not hold this conflict
            # (SUMO: willPass == false / request withdrawn).
            return (b, a, "stalled_foe") if idle_a else (a, b, "stalled_foe")
        stop_a, stop_b = self.can_stop(a, z.a_in), self.can_stop(b, z.b_in)
        ta_in, tb_in = self.arrival(a, z.a_in), self.arrival(b, z.b_in)
        if stop_a != stop_b:
            return (b, a, "cannot_stop") if stop_a else (a, b, "cannot_stop")
        if not stop_a:
            return ((a, b, "cannot_stop") if (ta_in, a.vid) <= (tb_in, b.vid)
                    else (b, a, "cannot_stop"))
        ca, cb = a.commit_time is not None, b.commit_time is not None
        if ca and cb:
            return ((a, b, "committed") if (a.commit_time, -a.front, a.vid) <=
                    (b.commit_time, -b.front, b.vid) else (b, a, "committed"))
        if ca or cb:
            x, y = (a, b) if ca else (b, a)
            zx_in, zx_out = (z.a_in, z.a_out) if ca else (z.b_in, z.b_out)
            zy_in, zy_out = (z.b_in, z.b_out) if ca else (z.a_in, z.a_out)
            tx_in = self.arrival(x, zx_in)
            ty_out = self.gone(y, zy_in, zy_out, z.kind, x.min_gap)
            if ty_out + self.follow_gap(x) <= tx_in:
                return y, x, "natural"
            if (x.speed < 0.5 and self.held_before(x, zx_in, stream=(y.arm, y.turn)) and
                    not self.held_before(y, zy_in, but=x.vid)):
                return y, x, "held"
            # The major yields to a committed vehicle if it can do so with a
            # firm but normal deceleration; otherwise the committed vehicle,
            # if it still can, lets the major pass (SUMO: brake for leader).
            if self.can_stop(y, zy_in, 1.5 * y.decel) or not self.can_stop(x, zx_in, 1.5 * x.decel):
                return x, y, "committed"
            return y, x, "committed_yields"
        # Do not let a continuous stream of equally green traffic keep
        # reordering ahead of a vehicle that has already waited several
        # seconds. This applies only after occupancy and braking checks above.
        threshold = self.p.green_priority_after
        aged_a, aged_b = a.wait_time >= threshold, b.wait_time >= threshold
        if aged_a != aged_b:
            return (a, b, "aged_priority") if aged_a else (b, a, "aged_priority")
        if aged_a and abs(a.wait_time - b.wait_time) >= 0.2:
            return ((a, b, "aged_priority") if a.wait_time > b.wait_time
                    else (b, a, "aged_priority"))
        return ((a, b, "mutual") if (ta_in, a.vid) <= (tb_in, b.vid)
                else (b, a, "mutual"))

    def held_before(self, f: Agent, z_in, but=None, stream=None):
        """Whether a conflict made ``f`` stop before path coordinate ``z_in`` in the last
        step, leaving out the vehicle ``but`` and the vehicles of ``stream`` (arm, turn)."""
        if not self.p.held_not_coming:
            return False
        for target, vid, arm, turn in self.__dict__.get("_holds", {}).get(f.vid, ()):
            if target <= z_in and vid != but and (arm, turn) != stream:
                return True
        return False

    # ------------------------------------------------------------ minor gate
    def minor_blocked(self, m: Agent, foes, grouped: bool):
        """SUMO ``opened()`` for an uncommitted minor ``m`` (whole crossing).

        Not used by :meth:`decide`, which claims zones one by one through
        :meth:`zone_verdict`; kept as the reference single-wait-point gate.

        ``foes`` is a list of ``(foe, zones)`` with zones seen from ``m``
        (z.a_* on m's path). Returns ``(blocker_vid | None, mode)`` where mode is
        "gap", "forced" or "group" when not blocked.
        """
        imp = self.impatience(m)
        mode = "gap"
        for f, zones in foes:
            for z in zones:
                if f.back >= z.b_out or m.back >= z.a_out:
                    continue
                if self.in_zone(f, z.b_in, z.b_out):
                    return f.vid, None
                tm_in, tm_out = self.arrival(m, z.a_in), self.leave(m, z.a_out)
                tf_in, tf_out = self.arrival(f, z.b_in), self.leave(f, z.b_out)
                if tf_out + self.follow_gap(m) <= tm_in:
                    continue  # pass behind the foe
                need = tm_out + self.timegap(m)
                if tf_in >= need:
                    continue  # pass ahead with the full time gap
                forceable = (not self.is_minor(f) and f.commit_time is None and
                             not f.stalled and self.can_stop(f, z.b_in))
                if not forceable:
                    if f.stalled and not self.in_zone(f, z.b_in, z.b_out):
                        continue
                    return f.vid, None
                if f.hold_time >= self.max_yield(f):
                    self.stats["major_patience"] += 1
                    return f.vid, None
                if grouped and self.can_stop(f, z.b_in, self.p.forced_decel_share * f.max_decel):
                    mode = "group"
                    continue
                if imp <= 0.0:
                    return f.vid, None
                dec = imp * self.p.forced_decel_share * f.max_decel
                t_brake = braking_arrival(z.b_in - f.min_gap - f.front, f.speed, dec)
                t_brake = tf_in + 30.0 if t_brake == INF else max(t_brake, tf_in)
                t_eff = (1.0 - imp) * tf_in + imp * t_brake
                if t_eff >= need and self.can_stop(f, z.b_in, dec):
                    if mode == "gap":
                        mode = "forced"
                    continue
                return f.vid, None
        return None, mode

    def _slips_past(self, g: Agent, c: Agent, zones):
        """May rider ``g`` pass standing body ``c`` (zones seen from g)?
        True when c stands (stalled, or held ``slip_after`` s) and every point
        of g's path inside the shared zones keeps ``slip_margin`` m clear of
        c's body, extended ``slip_reach`` m ahead for the start it may make."""
        p = self.p
        if (not g.motorbike or c.speed >= 0.5 or c.units is not None or
                c.xy is None or c.heading is None):
            return False
        if not (c.stalled or c.hold_time >= p.slip_after):
            return False
        smp = self.zones.sample(g.movement)
        lo = max(g.back, min(q.a_in for q in zones) - 1.0)
        hi = max(q.a_out for q in zones) + 1.0
        if hi <= lo:
            return False
        cx, cy = c.xy
        tx, ty = c.heading
        half_len = c.length / 2.0
        front_reach = half_len + p.slip_reach
        need = g.half_width + p.slip_margin
        need2 = need * need
        pts = smp.points
        ss = smp.s
        for k in range(len(ss)):
            sk = ss[k]
            if sk < lo or sk > hi:
                continue
            dx = pts[k, 0] - cx
            dy = pts[k, 1] - cy
            along = dx * tx + dy * ty
            across = dy * tx - dx * ty
            ea = max(0.0, -half_len - along, along - front_reach)
            ec = max(0.0, abs(across) - c.half_width)
            if ea * ea + ec * ec < need2:
                return False
        return True

    def weave(self, g: Agent, c: Agent, zones):
        """New-phase vehicle ``g`` against leftover ``c`` (zones seen from g).

        "behind": g arrives after c has cleared; "ahead": g clears every
        shared zone before c can arrive (or c is stuck behind its own leader);
        "wait": otherwise. A green vehicle never STOPS inside such a zone
        (enforced after all targets are known), so weaving cannot gridlock.
        """
        if not self.p.weave or any(self.in_zone(c, q.b_in, q.b_out) for q in zones):
            # The leftover is already in a shared zone (or weaving is off):
            # g can only go behind it. It does so whenever the leftover is
            # moving and will have left every shared zone before g gets
            # there. Being inside a zone used to mean "wait" outright, which
            # held a vehicle at the stop line for a leftover that was about
            # to leave a zone 30-40 m ahead of it.
            if self.idle(c) or c.speed < 0.5:
                return "wait"
            behind_only = all(self.gone(c, q.b_in, q.b_out, q.kind, g.min_gap) +
                              self.follow_gap(g) <= self.arrival(g, q.a_in) for q in zones)
            return "behind" if behind_only else "wait"
        tg = self.timegap(g)
        # A leftover that has been standing, held at a conflict, for a while
        # is not coming: waiting for it (a right turner parked in the merge
        # it must leave, yielding to a car that is itself blocked) closes a
        # ring that nothing else opens.
        # Do not permanently starve a clearing vehicle that has open road ahead
        # and is held only by weave/ahead streams once it waits 2*squeeze_after.
        far_enough = all(q.b_in - c.front >= 3.0 for q in zones)
        stuck = far_enough and (
            c.stalled or (c.speed < 0.5 and c.hold_time >= self.p.squeeze_after and
                          not self._starving(c))
        )
        behind = ahead = True
        for q in zones:
            g_in, c_in = self.arrival(g, q.a_in), self.arrival(c, q.b_in)
            if not (self.gone(c, q.b_in, q.b_out, q.kind, g.min_gap) + self.follow_gap(g) <= g_in):
                behind = False
            if not (stuck or self.goes_ahead(g, c, q, c_in, tg)):
                ahead = False
        if behind:
            return "behind"
        if ahead and (stuck or all(self.can_stop(c, q.b_in) for q in zones)):
            return "ahead"
        return "wait"

    def zone_verdict(self, m: Agent, f: Agent, z: Zone, leader, first_over):
        """May minor ``m`` enter zone ``z`` (z.a_* on m's path) shared with ``f``?

        Returns ("ok", mode) with mode "behind" (f passes first, no action),
        "ahead" (m clears before f arrives + timegap), "forced" (f can still
        brake: SUMO impatience), "group" (m follows a group member that is
        already going ahead of f), "claimed" (m is already in the zone), or
        ("block", reason).
        """
        if self.in_zone(m, z.a_in, z.a_out):
            return "ok", "claimed"
        if self.in_zone(f, z.b_in, z.b_out):
            if f.speed > 0.5:
                t_clear = self.gone(f, z.b_in, z.b_out, z.kind, m.min_gap)
                if self.arrival(m, z.a_in) >= t_clear + self.follow_gap(m):
                    return "ok", "behind"
            return "block", "in_zone"
        tm_in, tm_out = self.arrival(m, z.a_in), self.leave(m, z.a_out)
        tf_in = self.arrival(f, z.b_in)
        if self.gone(f, z.b_in, z.b_out, z.kind, m.min_gap) + self.follow_gap(m) <= tm_in:
            return "ok", "behind"
        if (m.vid, f.vid) in self._conceded and not self.in_zone(m, z.a_in, z.a_out):
            # f runs in front of m: m brakes for it like for any major.
            return "block", "conceded"
        if (self.p.gap_model == "logit" and m.turn in ("left", "uturn") and f.arm_green and
                not self.is_minor(f) and f.commit_time is None):
            return self.logit_verdict(m, f, z, leader, first_over, tm_in, tm_out, tf_in)
        need = self.gone(m, z.a_in, z.a_out, z.kind, f.min_gap) + self.timegap(m)
        if self.goes_ahead(m, f, z, tf_in, self.timegap(m)):
            return "ok", "ahead"
        if f.on_junction and not f.arm_green:
            # Left over from the previous phase: weave through it only in a
            # clear gap (the box rule below keeps m from stopping in its way).
            mode = self.weave(m, f, [z])
            if mode == "ahead":
                return "ok", "ahead"
            if mode == "behind":
                return "ok", "behind"
            return "block", "clearing"
        if self.is_minor(f) or f.commit_time is not None:
            # A U-turn never has priority (SUMO NBRequest::setBlocking: "this
            # link is always not priorised"): it waits for any other minor or
            # committed vehicle it cannot pass behind (checked above).
            if (self.p.pass_waiting_minor and f.commit_time is None and f.speed < 0.5 and
                    f.hold_time > 0.0 and
                    self.__dict__.get("_minor_stops", {}).get(f.vid, INF) <= z.b_in):
                return "ok", "ahead"
            if m.turn == "uturn" and f.turn != "uturn":
                return "block", "uturn_yield"
            # Another left turner or a vehicle clearing the junction: whoever
            # reaches the zone first keeps it.
            if (tm_in, m.vid) < (tf_in, f.vid) and not self.in_zone(f, z.b_in, z.b_out):
                return "ok", "ahead"
            return "block", "mutual"
        if f.stalled:
            return "ok", "forced"  # stuck behind its own leader: not passing
        if f.speed < 0.5 and any(first is not m for first in self._hard_held.get(f.vid, ())):
            # Standing because a third vehicle physically blocks it (a body in
            # its zone, or a leftover it must let clear): like a foe stuck
            # behind its own leader, it will not pass now. Waiting for it
            # (or letting it "reclaim" its turn) closed rings such as
            # leftover -> left turner -> through -> leftover (seed 2, random
            # policy). If it is released later, m is in its zone first and
            # the in-zone order makes it wait.
            return "ok", "forced"
        if tm_in >= tf_in:
            # SUMO applies impatience only when ego would reach the conflict
            # first (MSLink::blockedByFoe: arrivalTime < foe arrivalTime). A
            # through vehicle starting from the stop line reaches the conflict
            # in front of it before an opposing left turner does.
            return "block", "foe_first"
        if f.speed < 0.5 and f.hold_time > 0.0:
            # A foe waiting at the edge of this zone is pushed back only for a
            # while; then it inches in itself and reclaims its turn.
            reclaim = self.p.reclaim_after_moto if f.motorbike else self.p.reclaim_after_car
            if f.hold_time >= reclaim:
                self.stats["major_patience"] += 1
                return "block", "reclaim"
            return "ok", "forced"
        if m.turn == "right" and not self.p.right_turns_force and f.turn == "through":
            return "block", "gap"
        if not self.can_stop(f, z.b_in):
            return "block", "cannot_stop"
        if f.hold_time >= self.max_yield(f):
            self.stats["major_patience"] += 1
            return "block", "patience"
        if (leader is not None and tm_in < tf_in + 1.0 and
                any(g is leader for g in first_over.get(f.vid, ()))):
            if self.can_stop(f, z.b_in, self.p.forced_decel_share * f.max_decel):
                return "ok", "group"
        imp = self.impatience(m)
        if imp <= 0.0:
            return "block", "gap"
        dec = imp * self.p.forced_decel_share * f.max_decel
        t_brake = braking_arrival(z.b_in - f.min_gap - f.front, f.speed, dec)
        t_brake = tf_in + 30.0 if t_brake == INF else max(t_brake, tf_in)
        t_eff = (1.0 - imp) * tf_in + imp * t_brake
        if t_eff >= need and self.can_stop(f, z.b_in, dec):
            return "ok", "forced"
        return "block", "gap"

    # ------------------------------------------------------------ main step
    def decide(self, agents: Iterable[Agent], now=0.0, body_blocks=(), contacts=()):
        """Return ``(stop, commits)``.

        ``stop`` maps vid to ``(stop_s, obstacle_speed)`` (``inf`` = free);
        ``commits`` is the set of minors that commit to crossing this tick.
        ``body_blocks`` is optional ``(blocked_vid, blocker_vid)`` pairs from
        physical body-overlap resolution so wait cycles closed by tight body
        contacts are still visible to cycle breaking and ring squeeze.
        ``contacts``: the ``(stopped, other)`` pairs of the body guard alone.
        """
        agents = list(agents)
        # Round 9 (07/12/2026): a standing minor whose body is inside a through vehicle's
        # zone is committed before anything else reads ``commit_time``
        # (``NegotiationParams.inside_commit``); reported in ``commits`` at the end.
        b_new = self._inside_commit(agents, now) if self.p.inside_commit else ()
        if self.p.blocked_holder:
            self._bh_begin(agents, now, body_blocks)
        stop = {ag.vid: (INF, 0.0) for ag in agents}
        live = {ag.vid for ag in agents}
        until = now + self.p.contact_memory
        self._contacts = {k: t for k, t in self.__dict__.get("_contacts", {}).items()
                          if now <= t and k[0] in live and k[1] in live}
        if self.p.contact_memory > 0.0:
            self._contacts.update(dict.fromkeys(contacts, until))
        self.retarget_requests = set()
        self.creep_caps = {}
        # (turning vid, opposing vid): gap waits found on a loop in the last step, and
        # those released since then whose opposing vehicle still stands.
        loop_gaps = self.__dict__.setdefault("_loop_gaps", set())
        loop_goes = set()
        held_claims = self.__dict__.setdefault("_uturn_claims", set())
        held_now = set()
        self._accepted = {k for k in self._accepted if k[0] in live and k[1] in live}
        self._seen_gaps = {k for k in self._seen_gaps if k[0] in live and k[1] in live}
        self._conceded = {k for k in self._conceded if k[0] in live and k[1] in live}
        ewt_store = self.__dict__.setdefault("_uturn_ewt", {})
        decisions = []
        edges = []  # [first, second, zones seen from second, reason]
        apart_sym = self.p.apart_symmetric
        ring_on = self.p.diverge_ring_release
        diverge_holds = []     # (follower vid, leader vid) of the diverge holds of this tick
        ring_released = self.__dict__.setdefault("_diverge_released", {}) if ring_on else None
        ring_seen = []         # released pairs that the diverge branch evaluated this tick
        self._last_follow = None
        pending = [ag for ag in agents if not ag.passive and self.is_minor(ag)
                   and ag.commit_time is None]
        pending_ids = {ag.vid for ag in pending}
        # A frozen EWT ends with the vehicle's wait: committed vehicles and
        # vehicles that disappeared are no longer pending.
        for vid in [vid for vid in ewt_store if vid not in pending_ids]:
            del ewt_store[vid]
        zone_cache = {}
        uturn_v2 = self.p.uturn_gap_v2

        # Green vehicles that must yield to a leftover of the previous phase
        # on real timing (not merely share a zone with one), each with the
        # speed of the slowest leftover it yields to.
        self.clearing_holds = {}
        pending_box_checks = []

        def uncleared(a, b):
            k = (a.vid, b.vid)
            if k not in zone_cache:
                zone_cache[k] = [z for z in self.zones.zones(a.movement, b.movement)
                                 if a.back < z.a_out and b.back < z.b_out]
            return zone_cache[k]

        zone_lookup = self.zones.zones
        oriented_get = self.zones._oriented.get
        # (corridor, passive, movement) per agent, read once per tick.
        keys = [(ag.corridor, ag.passive, ag.movement) for ag in agents]
        n_agents = len(agents)
        for i, a in enumerate(agents):
            a_corridor, a_passive, a_movement = keys[i]
            for j in range(i + 1, n_agents):
                b_corridor, b_passive, b_movement = keys[j]
                if a_corridor != b_corridor:
                    if a_passive or b_passive:
                        continue
                    # Paths that never meet: nothing to decide (as before).
                    met = oriented_get((a_movement, b_movement))
                    if met is None:
                        met = zone_lookup(a_movement, b_movement)
                    if not met:
                        continue
                b = agents[j]
                if a_corridor == b_corridor:
                    # Same connector: car following is done by the simulator
                    # on each road, but not across the stop-line seam.
                    if a.road != b.road and (a.movement == b.movement or
                                             self.zones.zones(a.movement, b.movement)):
                        # The zone map compares all points along two paths.
                        # Parallel motorcycle sublanes can therefore form a
                        # spurious all-length zone although their live bodies
                        # are laterally separated at the seam.
                        # This holds for every vehicle type: the conflict
                        # band of a car is widened for the sweep of its
                        # corners, so a car at the line "followed" whatever
                        # stood or moved one sublane to its side and was kept
                        # there with a clear lane in front of it. On the
                        # connector itself the simulator lets the same two
                        # bodies run side by side.
                        if self.laterally_apart(a, b):
                            continue
                        # The vehicle on the downstream road (the connector)
                        # always leads. Comparing fronts alone let a long car
                        # still on the approach "lead" a motorbike already on
                        # the connector while the simulator's car following
                        # ordered them the other way: a permanent mutual wait.
                        a_down = not a.road.endswith("_in")
                        b_down = not b.road.endswith("_in")
                        if a_down != b_down:
                            lead, foll = (a, b) if a_down else (b, a)
                        else:
                            lead, foll = (a, b) if a.front >= b.front else (b, a)
                        if ((lead.units is not None or foll.units is not None) and
                                lead.front - lead.length / 2.0 <= foll.front):
                            # Beside a long rigid body, not ahead of it: more
                            # than half of the "leader" is alongside, so only
                            # the lateral checks apply. A stop at
                            # ``lead.back`` lay metres behind the truck's own
                            # nose (a stop from speed in one tick). A body
                            # mostly ahead stays a leader: across the seam
                            # jog the two paths converge.
                            continue
                        target = lead.back - foll.min_gap
                        if target < stop[foll.vid][0]:
                            stop[foll.vid] = (target, lead.speed)
                        self.stats["seam_follow"] += 1
                        decisions.append(PairDecision(lead.vid, foll.vid, None, "seam_follow"))
                    continue
                zones = uncleared(a, b)
                if not zones:
                    continue
                if a.arm == b.arm and self.p.same_arm_cross:
                    met = self._crossing(a, b)
                    if met is not None:
                        # A left turner that starts on the right of a through vehicle
                        # of its approach: their paths cross past the stop line.
                        # The rules for paths that only separate let both go, and the
                        # body guard stopped one of them dead (22/12/2026). If they
                        # would touch soon, who gets to the crossing first goes first.
                        # (Ordering every such pair cost NW 8 % of its flow.)
                        met = [q for q in met if a.back < q.a_out and b.back < q.b_out]
                        if met and self._closing_in(a, b):
                            z = min(met, key=lambda q: min(q.a_in - a.front, q.b_in - b.front))
                            first, second, reason = self.order_active(a, b, z)
                            if (first.turn == "left" and reason not in FIXED_REASONS and
                                    first.vid in self.__dict__.get("_minor_stops", {})):
                                # It waits for its gap further on anyway.
                                first, second, reason = second, first, "gives_way"
                            edges.append([first, second, [q if second is a else q.swapped()
                                                          for q in met], reason])
                            self.stats["same_arm_cross"] = self.stats.get("same_arm_cross", 0) + 1
                        continue
                if self.p.slip_standing and (a.motorbike or b.motorbike):
                    slip_a = self._slips_past(a, b, zones)
                    slip_b = self._slips_past(b, a, [q.swapped() for q in zones])
                    if slip_a != slip_b:
                        self.stats["slip"] = self.stats.get("slip", 0) + 1
                        continue
                ca, cb = self.clearing(a), self.clearing(b)
                if (ca != cb and self.p.clearing_new_window > 0.0 and
                        (b if ca else a).green_age > self.p.clearing_new_window):
                    ca = cb = False
                if ca != cb and a.arm != b.arm:
                    # Phase change: a vehicle left over from the previous phase
                    # crosses first; the new phase waits before (never inside)
                    # every zone it still has to cross, so no cross-phase
                    # gridlock can form in the middle of the junction.
                    c, g = (a, b) if ca else (b, a)
                    g_inside = any((self.in_zone(g, q.a_in, q.a_out) if g is a
                                    else self.in_zone(g, q.b_in, q.b_out)) for q in zones)
                    if not g_inside:
                        seen_g = [q if g is a else q.swapped() for q in zones]
                        mode = self.weave(g, c, seen_g)
                        if mode == "behind":
                            continue  # g reaches the zone after c has gone
                        if mode == "ahead" and self.p.box_clear and not g.on_junction:
                            tg = self.timegap(g)
                            pure_ahead = all(self.goes_ahead(
                                g, c, q, self.arrival(c, q.b_in), tg) for q in seen_g)
                            stuck_far = all(q.b_in - c.front >= 3.0 for q in seen_g) and (
                                c.stalled or (c.speed < 0.5 and
                                              c.hold_time >= self.p.squeeze_after and
                                              not self._starving(c))
                            )
                            if pure_ahead or stuck_far:
                                pending_box_checks.append((g, c, seen_g))
                                if g.vid not in pending_ids:
                                    continue
                            else:
                                mode = "wait"
                        if mode == "ahead":
                            if g.vid in pending_ids:
                                # The minor gate below evaluates these zones in path
                                # order. An additional weave edge would keep the
                                # foe waiting even when that gate returns the claim.
                                continue
                            # Lach doan: g slips through ahead of the leftover
                            # vehicle, which waits a moment if it must.
                            edges.append([g, c, [q.swapped() for q in seen_g], "weave"])
                            self.stats["weave"] += 1
                            continue
                        g_first = min(seen_g, key=lambda q: q.a_in)
                        c_first = min(seen_g, key=lambda q: q.b_in)
                        if (not self.can_stop(g, g_first.a_in) and
                                self.can_stop(c, c_first.b_in)):
                            # Already too close to stop before the zone (it
                            # was clear when it came this far): it crosses
                            # and the leftover, which still can, waits. The
                            # rule above stopped a rider at 7.9 m/s 0.4 m
                            # before the zone in one tick (01/12/2026 audit).
                            edges.append([g, c, [q.swapped() for q in seen_g], "cannot_stop"])
                            self.stats["cannot_stop"] += 1
                            continue
                        edges.append([c, g, seen_g, "clearing"])
                        self.clearing_holds[g.vid] = min(
                            c.speed, self.clearing_holds.get(g.vid, INF))
                        continue
                z = min(zones, key=lambda q: min(q.a_in - a.front, q.b_in - b.front))
                if a.arm == b.arm and z.kind == "diverge":
                    # Same approach, paths that separate: plain car following
                    # behind the leader's back until the paths have split.
                    # A wide predicted corridor can touch the next sublane
                    # even when the two bodies are currently side by side.
                    # Do not turn that future possibility into a same-lane
                    # follower stop tens of metres before the junction.
                    if (a.road.endswith("_in") and b.road.endswith("_in") and
                            abs(a.lateral_shift - b.lateral_shift) >=
                            a.half_width + b.half_width + 0.15):
                        continue
                    # One of them has crossed the line: lateral shifts are
                    # road-local, so measure in the plane. Bodies that are
                    # apart sideways on paths that only separate further are
                    # not leader and follower (a through vehicle at the line
                    # beside a left turner that has just entered).
                    if ring_on:
                        # A pair whose diverge hold sat in a wait ring for
                        # ``squeeze_after`` s is released (07/12/2026, see
                        # ``_diverge_ring_update``): skipped like a pair that is
                        # apart in the plane.
                        pair_key = (a.vid, b.vid) if a.vid < b.vid else (b.vid, a.vid)
                        if pair_key in ring_released:
                            ring_seen.append(pair_key)
                            continue
                    if (self.apart_in_plane(a, b, 0.15, apart_sym) and
                            not self._closing_in(a, b)):
                        continue
                    # As at the seam: a vehicle already on its connector is
                    # ahead of one still on the approach, whatever the path
                    # coordinates (rebased through the seam pose) say.
                    a_down = not a.road.endswith("_in")
                    b_down = not b.road.endswith("_in")
                    if a_down != b_down:
                        lead, foll = (a, b) if a_down else (b, a)
                    else:
                        # Order by body centre, like the simulator's own car
                        # following. Ordering by front made a short vehicle
                        # "follow" a long one that is beside or behind it.
                        lead, foll = ((a, b) if a.front - a.length / 2.0 >=
                                      b.front - b.length / 2.0 else (b, a))
                    target = lead.back - foll.min_gap
                    if target < stop[foll.vid][0]:
                        stop[foll.vid] = (target, lead.speed)
                    self.stats["diverge"] += 1
                    decisions.append(PairDecision(lead.vid, foll.vid, None, "diverge"))
                    if ring_on:
                        diverge_holds.append((foll.vid, lead.vid))
                    continue
                elif a.vid in pending_ids or b.vid in pending_ids:
                    # Majors ignore minors waiting at their wait point unless
                    # the minor's body is physically in the conflict zone.
                    m, f = (a, b) if a.vid in pending_ids else (b, a)
                    zm = z if m is a else z.swapped()
                    if self.in_zone(m, zm.a_in, zm.a_out) and not self.in_zone(f, zm.b_in, zm.b_out):
                        first, second, reason = m, f, "in_zone"
                    else:
                        continue  # handled by the minor gate below
                else:
                    first, second, reason = self.order_active(a, b, z)
                seen = [q if second is a else q.swapped() for q in zones]
                edges.append([first, second, seen, reason])

        bh = self._bh_ctx
        if bh is not None:
            # A concession of ``blocked_holder`` ends with the pair: it is dropped when the
            # pair was not evaluated this tick (a vehicle is gone, the paths no longer meet).
            conc = bh["conc"]
            for key in [k for k in conc if k not in bh["seen"]]:
                del conc[key]
                self.stats["blocked_holder_drop_unseen"] = (
                    self.stats.get("blocked_holder_drop_unseen", 0) + 1)

        # Leftovers have absolute priority over a green vehicle that is not
        # free to go. A vehicle that must wait for one leftover may not at
        # the same time slip ahead of another: it would stand in the box
        # holding the second while the first is held by something else, and
        # the two phases lock (seed 1, fixed plan, tick ~1,500).
        for item in edges:
            if item[3] == "weave" and item[0].vid in self.clearing_holds:
                item[0], item[1] = item[1], item[0]
                item[2] = [q.swapped() for q in item[2]]
                item[3] = "clearing"
        # What holds a vehicle and cannot be negotiated, besides the fixed edges:
        # bodies in the way, the vehicle ahead in a queue, the leader on a
        # diverging path. (22/12/2026) They used to be looked at only when claims
        # were given back, so a loop of pair decisions closed by a queue stayed
        # until a body squeezed through.
        queues = [(follower.vid, lead.vid) for follower, lead in self._follow_edges(agents)]
        self._last_follow = queues   # reused by ``_diverge_ring_update`` (same tick)
        relations = [*body_blocks, *queues]
        if self.p.queue_in_loops:
            relations += diverge_holds
            self._break_cycles(edges, relations)
        else:
            self._break_cycles(edges, body_blocks)

        # Minor gate with creeping (nhich dan / cuop duong). A left turner does
        # not wait for one gap across the whole opposing stream: it enters the
        # junction and claims the conflict zones ONE BY ONE, in path order,
        # as each becomes takeable (gap, forcing a foe that can still brake,
        # or following its group). It stops just before the first zone it
        # cannot take, possibly in the middle of the stream, where through
        # vehicles of the sublanes it already blocks must stop or filter past.
        commits = set()
        minor_waits = []  # (blocking foe, waiting minor)
        # (foe, minor) of the claims a minor withdraws because it could not use them:
        # it waits for something else further on, not for that foe (22/12/2026).
        parked = []
        # (held vid, holder vid): turning vehicles stopped by a body that is in the zone
        # already. Nothing to negotiate: a fixed relation of the second pass below.
        body_waits = []
        # Who physically holds whom before the minor gate runs.
        self._hard_held = {}
        for first, second, _, reason in edges:
            if reason in ("in_zone", "both_in_zone", "clearing", "cannot_stop"):
                self._hard_held.setdefault(second.vid, []).append(first)
        active = [ag for ag in agents if not ag.passive and ag.vid not in pending_ids]
        diverge_followers = {d.second for d in decisions if d.reason == "diverge"}
        # A U-turner does not wait for a foe that stands behind it on a diverging
        # path (04/12/2026, ``uturn_retarget``): the foe cannot pass it, and
        # the two wait for each other for good (a left turner behind a car that
        # retargeted to a swing connector, whose arc crosses the left turn
        # deeper in the junction: seed 1, car 1112 at NW stood 270 s).
        diverge_behind = {}
        if self.p.uturn_retarget:
            for d in decisions:
                if d.reason == "diverge":
                    diverge_behind.setdefault(d.first, set()).add(d.second)
        first_over = {}   # foe vid -> minors that go ahead of it this tick
        claimed = []      # (minor, zones on its path it may enter this tick)
        # Riders that actually stopped at the opposing stream form a front
        # row. Remember its exposed side even on the tick the foe disappears.
        previous = getattr(self, "_waiting_left", {})
        staged = {m.vid: m for m in pending if m.vid in previous and
                  m.speed < 0.5 and m.on_junction and not m.stalled}
        watching = {vid: previous[vid] for vid in staged}
        self._waiting_left = {}
        by_id = {ag.vid: ag for ag in agents}

        def start_neighbours(m):
            if (m.vid not in staged or m.vid in self._hard_held or
                    stop[m.vid][0] - m.front <= 1.0):
                return
            del staged[m.vid]
            # Neighbours link a continuous row. Its far end must see the
            # same start even if it is several sublanes away from m.
            remaining = dict(staged)
            front_row = [m]
            while front_row:
                neighbour = front_row.pop()
                for vid, g in tuple(remaining.items()):
                    if (g.corridor == neighbour.corridor and
                            abs(g.front - neighbour.front) <= self.p.group_gap and
                            abs(g.connector_shift - neighbour.connector_shift) <= self.p.group_gap and
                            self.laterally_apart(g, neighbour, margin=0.0)):
                        watching[vid] = _LeftTurnWait(previous[vid].exposure, m.vid,
                                                      m.front, now + 0.8)
                        front_row.append(remaining.pop(vid))

        self._update_group_claims(pending, edges, now)
        claimers = set()  # minors that claim a zone ahead of a through vehicle
        # U-turns are gated last: they see every other minor that claimed a
        # zone this tick and yield to it (``zone_verdict``), while no other
        # minor waits for an uncommitted U-turn (29/11/2026).
        for m in sorted(pending, key=lambda g: (
                g.turn == "uturn",
                previous[g.vid].exposure if g.vid in staged else (INF, INF),
                -g.front, g.vid if g.vid in staged else "")):
            items = []  # (zone on m's path, foe)
            m_corridor, m_arm, m_movement = m.corridor, m.arm, m.movement
            m_uturn = m.turn == "uturn"
            # Creeping U-turn (04/12/2026): holds only before the same-arm
            # left-turn corridor or with its tail clear of it, goes when the
            # segment up to H1 is free, forces after ``uturn_force_after`` s
            # (MO_HINH_QUAY_DAU.md 11.3; replaces the wait line and the
            # whole-path rule below).
            creep = m_uturn and self.p.uturn_creep
            # Creeping and claiming (05/12/2026, ``uturn_creep_claim``): no
            # segment and no hold point, zone by zone along the whole path;
            # on while its arm is plain green or once it is inside the box.
            claim_on = (creep and self.p.uturn_creep_claim and
                        ((m.arm_green and m.clean_green) or m.on_junction))
            # Plain green (not a yellow "go"): the early, gentle yield of
            # right turners and the green left for the whole turn count only
            # then. ``asking``: at the head, within the claim distance of the
            # stop line or past it.
            plain_green = claim_on and m.arm_green and m.clean_green
            asking = plain_green and m.front >= -self.p.uturn_claim_distance
            # D1: it does not move past its stop line unless the green lasts
            # for the whole turn (path left plus its own length, accelerating
            # at its accel up to its curve cap; the yellow is not counted).
            # Only while it can still stop at its comfortable deceleration.
            line_hold = (plain_green and not m.on_junction and m.green_left < INF and
                         m.front < 0.0 and m.speed * m.speed / (2.0 * max(m.decel, 0.1))
                         <= -m.front + 0.05 and
                         m.green_left < self._uturn_clear_time(m))
            claims_on = claim_on and not line_hold
            wait_line = INF if creep else m.uturn_wait_line
            behind = diverge_behind.get(m.vid, ()) if m_uturn else ()
            for f in active + [c for c, _ in claimed]:
                if f is m or f.corridor == m_corridor or f.vid in behind:
                    continue
                # Same approach: car following, except where a U-turn path
                # crosses another path of its arm (a car U-turning from
                # sublanes off the median crosses the left turns inside it).
                same_arm = f.arm == m_arm
                if same_arm and not m_uturn and f.turn != "uturn":
                    continue
                if not zone_lookup(m_movement, f.movement):
                    continue
                # Two U-turners of one arm on different connectors can also
                # merge into one exit sublane, and car following does not
                # reach across connectors (random exit lane, 30/11/2026).
                # (f.corridor != m_corridor here: the connectors differ.)
                for q in uncleared(m, f):
                    if same_arm and q.kind != "cross" and (
                            q.kind != "merge" or not (m_uturn and f.turn == "uturn")):
                        continue
                    if (m_uturn and uturn_v2 and not same_arm and q.kind == "merge" and
                            f.turn == "through" and
                            self._uturn_relation(m, f, q) == "beside"):
                        continue  # runs alongside: not a conflict (MO_HINH 2.10)
                    items.append((q, f))
            watch = watching.get(m.vid)
            if watch is not None and watch.leader is not None:
                neighbour = by_id.get(watch.leader)
                # Give the next driver a visible cue. If the starter is
                # blocked again, the timeout lets its neighbours reconsider.
                if (neighbour is not None and now < watch.reassess_at and
                        neighbour.front < watch.leader_front + 0.15 and
                        not any(self.in_zone(m, q.a_in, q.a_out) for q, _ in items)):
                    stop[m.vid] = (min(m.front, stop[m.vid][0]), 0.0)
                    self._waiting_left[m.vid] = watch
                    continue
            if not items:
                ewt_store.pop(m.vid, None)
                start_neighbours(m)
                if line_hold:
                    # D1 with nothing in the way: it still waits at the line.
                    self.stats["uturn_green_hold"] = self.stats.get("uturn_green_hold", 0) + 1
                    self.stats["minor_wait"] += 1
                    stop[m.vid] = (min(0.0, stop[m.vid][0]), 0.0)
                    continue
                if (m.stream_in - m.front > m.speed * m.speed / (2.0 * max(m.decel, 0.1)) +
                        m.min_gap + self.p.decision_margin and self.p.left_clear_stream):
                    # Nobody is coming now, but it is not at the edge of the stream yet: it
                    # decides there. A car that committed 14 m before the stream made
                    # everybody who arrived in the next 8 s wait for it (22/12/2026).
                    continue
                if m.on_junction and (not m_uturn or (
                        self.p.uturn_whole_path and m.front >= wait_line
                        and m.vid not in diverge_followers and not m.stalled)):
                    # A U-turner does not commit on seeing no foe, nor just
                    # for having rolled over the line (MO_HINH_QUAY_DAU.md
                    # section 11.5); other minors keep committing here.
                    commits.add(m.vid)
                    m.commit_time = now
                continue
            items.sort(key=lambda it: it[0].a_in)
            # A group follower can take a cue only from a nearby member
            # already moving ahead of this foe.
            leader = None
            for g in pending:
                if (g.arm != m.arm or g.turn != m.turn or g.front <= m.front or
                        m.front < g.back - self.p.group_gap):
                    continue
                if m.turn == "left" and (g.speed < 0.5 or g.corridor != m_corridor or
                        abs(g.connector_shift - m.connector_shift) > self.p.group_gap):
                    continue
                if leader is None or g.front < leader.front:
                    leader = g
                if m.turn != "left":
                    break
            target, taken, blocker = (0.0 if line_hold else INF), [], None
            if line_hold:
                self.stats["uturn_green_hold"] = self.stats.get("uturn_green_hold", 0) + 1
            cand_pairs = set()
            # A U-turn goes only when it can take every zone still ahead of
            # it (all-or-nothing, see below): remember what this pass adds so
            # it can be undone.
            # Only a zone with a foe of ANOTHER arm counts (condition C_B of
            # MO_HINH_QUAY_DAU.md section 11.5): a same-arm crossing at the
            # stop line does not commit the U-turner.
            entered = any(f.arm != m_arm and self.in_zone(m, q.a_in, q.a_out)
                          for q, f in items)
            # Behind a same-arm leader whose path separates from its own (a
            # left turner of its arm, ``diverge``) it does not commit: it
            # would make the through vehicles it crosses wait for it while it
            # waits for that leader, and the leader for them. Car following
            # is not an edge ``_break_cycles`` can see (seed 2: the SE box
            # locked for 2 min, 29/11/2026).
            led = m.vid in diverge_followers
            commit_now = (m_uturn and (self.p.uturn_whole_path or creep) and entered and
                          not led)
            ahead = [q for q, _ in items if not self.in_zone(m, q.a_in, q.a_out)]
            # Creeping U-turn (04/12/2026): the corridor of the same-arm left
            # turns ends at ``left_end``; the first hold position past it is
            # H1 = left_end + length + margin (front coordinate), the other one
            # lies before the first corridor zone (``hold``). The segment is
            # every zone ahead that starts before H1. A U-turner that can still
            # stop before the corridor goes only if it can take the whole
            # segment (all-or-nothing up to H1, not to the end of the path);
            # past that point it may not stop between the corridor and H1
            # either, so a blocked segment zone no longer holds it (it goes,
            # the foe yields if it can). Zones beyond H1 are taken one by one
            # like a left turner's. No corridor (median-side motorbikes): it
            # creeps zone by zone from the start.
            into_left = self.p.uturn_creep_into_left
            span = (self._left_span(m) if creep and not claim_on else None)
            # D2: not creeping into the same-arm left-turn corridor
            # (``uturn_creep_into_left`` False): it holds before it, at
            # ``d2_hold``, unless every zone ahead can be taken now.
            d2_hold = INF
            if claims_on and not into_left:
                corridor_span = self._left_span(m)
                if corridor_span is not None:
                    hp = corridor_span[0] - m.min_gap
                    hp = hp if hp > 0.0 else 0.0
                    if (m.front <= hp + 0.05 and m.speed * m.speed /
                            (2.0 * max(m.decel, 0.1)) <= hp - m.front + 0.05):
                        d2_hold = hp
            hold, h1 = INF, -INF   # h1 = -inf: no segment
            seg_ahead, can_hold, creep_go, force_now = [], False, False, False
            if span is not None:
                hold = span[0]
                h1 = span[1] + m.length + self.p.uturn_hold_margin
                seg_ahead = [q for q in ahead if q.a_in - m.min_gap < h1]
                can_hold = bool(seg_ahead) and self.can_stop(
                    m, min(ahead[0].a_in, hold))
                creep_go = bool(seg_ahead) and not can_hold and not commit_now
                # R4, lan dong: standing at its hold point on green for
                # ``uturn_force_after`` s (``hold_time``: seconds held at low
                # speed by a conflict, a counter the adapter keeps), a U-turner
                # forces the through vehicles that can still brake.
                at_hold = (can_hold and m.arm_green and m.speed < 0.5 and
                           not m.stalled and
                           min(ahead[0].a_in, hold) - m.min_gap - m.front
                           <= 1.5 + m.min_gap)
                force_now = at_hold and m.hold_time >= self.p.uturn_force_after
                # Retarget (04/12/2026): held at hold point 1 on green for
                # ``uturn_retarget_after`` s and still on its approach road (a
                # candidate: ``decide`` keeps it only if it is held this tick).
                if (self.p.uturn_retarget and at_hold and m.road.endswith("_in") and
                        m.hold_time >= self.p.uturn_retarget_after):
                    self.retarget_requests.add(m.vid)
            if creep:
                all_or_nothing = not commit_now and can_hold
            else:
                all_or_nothing = (m_uturn and self.p.uturn_whole_path and not commit_now and
                                  bool(ahead) and self.can_stop(m, ahead[0].a_in))
            if commit_now:
                # Its body is in a zone of another arm (C_B, MO_HINH_QUAY_DAU.md
                # section 11.5) and it is not following a diverging leader: from
                # now on it crosses as a committed vehicle (SUMO: a vehicle
                # inside the junction keeps its link). Yielding to every
                # minor that arrives later (right turns on red merging where
                # a SE/NW car leaves) left it standing in the stream again.
                commits.add(m.vid)
                self.stats["uturn_committed"] = self.stats.get("uturn_committed", 0) + 1
            n_edges0, n_forced0 = len(edges), len(self.forced_events)
            stats0 = (self.stats["forced"], self.stats["group"])
            claim_stats0 = {k: self.stats[k] for k in _CLAIM_STATS if k in self.stats}
            rev_claims = []
            # Verdicts of the main-stream foes of a U-turner (MO_HINH 6-11);
            # the other pairs go through ``zone_verdict``.
            self._uturn_ewt_now = None
            path = (self._uturn_path(m, items, leader, first_over, agents,
                                     hold if can_hold else INF)
                    if m_uturn and uturn_v2 and self.p.gap_model == "logit" else {})
            blocked_any = kdk = patience = undone = False
            claim_keys, held_keys = set(), set()
            decided_block, claim_used = False, False
            self._stream_edge = INF
            if self.p.left_clear_stream and m.turn == "left":
                self._stream_edge = min((q.a_in for q, f in items if f.turn == "through" and
                                         f.arm != m_arm and q.kind == "cross"), default=INF)
                if m.stream_in > -INF:
                    self._stream_edge = min(self._stream_edge, m.stream_in)
            for idx, (q, f) in enumerate(items):
                if q.a_in >= target:
                    break
                verdict, mode = path.get(idx) or self.zone_verdict(
                    m, f, q, leader, first_over)
                if ((m.vid, f.vid) in loop_gaps and f.speed < 0.5 and
                        not self.in_zone(f, q.b_in, q.b_out)):
                    loop_goes.add((m.vid, f.vid))
                    if verdict == "block":
                        verdict, mode = "ok", "forced"
                        self.stats["loop_gap_release"] = self.stats.get("loop_gap_release", 0) + 1
                in_segment = q.a_in - m.min_gap < h1
                if (force_now and in_segment and verdict == "block" and
                        ((mode in ("gap", "unsafe") and idx in path) or
                         (mode == "uturn_yield" and f.turn == "right" and
                          self.p.uturn_force_right and f.commit_time is None)) and
                        not self.in_zone(f, q.b_in, q.b_out) and
                        self.can_stop(f, q.b_in,
                                      self.p.logit_force_decel_share * f.max_decel)):
                    # A through vehicle of the main stream that blocks by the gap
                    # model alone (R4); never a left turner of its arm, another
                    # minor, a committed or clearing vehicle (MO_HINH 12.1-12.2:
                    # the held vehicle stops or evades). ``uturn_force_right``
                    # (experimental, off) adds a right turner that has not
                    # committed.
                    verdict, mode, patience = "ok", "forced", True
                elif claims_on and verdict == "block" and (
                        self._holds_claim(m, f, q, held_claims) or
                        self._claims(m, f, q, mode, idx in path, ahead, asking, plain_green)):
                    # Claim (05/12/2026): the creep itself is the request, no
                    # hold-time wait and no hold point. A through vehicle of
                    # the main stream blocked by the gap model alone (within
                    # ``uturn_claim_distance`` of the zone, and the foe can
                    # still stop at ``logit_force_decel_share`` of its
                    # emergency deceleration), or a right turner that has not
                    # committed (early and gentle: m at the head asks, the
                    # right turner can stop at its comfortable deceleration)
                    # gets a stop point before the zone (the reverse claim
                    # below), or evades. Never a left turner of any arm,
                    # another minor, a committed, clearing or leftover
                    # vehicle, nor one that cannot stop. A claim holds: while
                    # the pair keeps it (``_uturn_claims``) the verdict stays
                    # "forced" whatever m's speed or distance, so the car does
                    # not stutter.
                    held = (m.vid, f.vid) in held_claims
                    verdict, mode = "ok", "forced"
                    claim_keys.add((id(q), f.vid))
                    if held:
                        held_keys.add((id(q), f.vid))
                    cand_pairs.add((m.vid, f.vid))
                elif (claims_on and (m.vid, f.vid) in held_claims and verdict == "ok" and
                        not self.in_zone(f, q.b_in, q.b_out)):
                    cand_pairs.add((m.vid, f.vid))
                if verdict != "ok":
                    blocked_any = True
                if verdict != "ok" and mode == "clearing":
                    self.clearing_holds[m.vid] = min(
                        f.speed, self.clearing_holds.get(m.vid, INF))
                if verdict == "ok":
                    if mode in ("ahead", "forced", "group"):
                        rev_claims.append((q, f, mode))
                    elif mode == "claimed":
                        edges.append([m, f, [q.swapped()], "in_zone"])
                        first_over.setdefault(f.vid, []).append(m)
                        taken.append(q)
                    else:
                        taken.append(q)
                    continue
                if (creep_go and in_segment and f.turn == "through" and f.arm_green and
                        f.commit_time is None and not self.in_zone(f, q.b_in, q.b_out)):
                    # Past its last hold position: it may not stand between the
                    # corridor and H1, so it goes on if a through vehicle of the
                    # main stream can brake for it (as forced left turners do)
                    # or it gets there first. Any other foe: as before.
                    go = (self.can_stop(f, q.b_in, self.p.logit_force_decel_share *
                                        f.max_decel) or
                          self.arrival(m, q.a_in) < self.arrival(f, q.b_in))
                else:
                    go = not self.can_stop(m, q.a_in) and (
                        self.can_stop(f, q.b_in) or
                        self.arrival(m, q.a_in) < self.arrival(f, q.b_in))
                if go:
                    # Too close to stop: it goes, the foe must yield if it can.
                    # That is not GO on the whole path, so it is no C_A
                    # (MO_HINH 11.5, formula 51).
                    kdk = kdk or (m_uturn and uturn_v2)
                    edges.append([m, f, [q.swapped()], "cannot_stop"])
                    first_over.setdefault(f.vid, []).append(m)
                    taken.append(q)
                    continue
                target = min(target, q.a_in - m.min_gap)
                decided_block = decided_block or mode != "approach"
                if (blocker is None and m.turn == "left" and m.on_junction and
                        m.speed < 0.5 and f.turn == "through" and f.arm_green and
                        q.kind == "cross" and target - m.front <= 1.0):
                    # The upstream edge on the foe's path faces the oncoming
                    # flow. Distance to our own zone breaks geometric ties.
                    self._waiting_left[m.vid] = _LeftTurnWait((q.b_in, q.a_in - m.front))
                blocker = blocker or f
                minor_waits.append((f, m))
                if mode == "in_zone":
                    body_waits.append((m.vid, f.vid))
            withdraw_after = self.p.claim_withdraw_after
            if withdraw_after < 0.0:
                stuck = (math.isfinite(target) and m.speed < 0.5 and
                         m.hold_time >= self.p.squeeze_after and
                         target - m.front <= 1.5 + m.min_gap)
            else:
                # Standing at its wait point, or behind a standing body: it
                # cannot reach the claimed zones now (30/11/2026).
                stuck = m.speed < 0.5 and (
                    (math.isfinite(target) and target - m.front <= 1.5 + m.min_gap and
                     m.hold_time >= withdraw_after) or m.stalled)
            if rev_claims and stuck:
                # A minor already stopped against a downstream wait point
                # cannot clear earlier zones: withdraw ahead/forced/group
                # claims that pin foes behind that stop.
                keep = []
                for q, f, mode in rev_claims:
                    if q.a_in - m.min_gap < h1:
                        # Creeping U-turn: standing in the segment is the point
                        # (R3), the held vehicle stops or evades.
                        keep.append((q, f, mode))
                        continue
                    target = min(target, q.a_in - m.min_gap)
                    decided_block = True
                    blocker = blocker or f
                    parked.append((f, m))
                rev_claims = keep
            if (math.isfinite(target) and rev_claims and withdraw_after >= 0.0 and
                    self.p.claim_clear_check):
                # Nor does a minor force its way into a zone it cannot leave
                # before its wait point (30/11/2026): it would stand in the
                # lane of the vehicle it made brake, and both would stand.
                # Unless it can no longer stop before that zone. Only forced
                # claims: going ahead of a far vehicle (ahead) or with its
                # group (group) still nibbles into the stream; dropping those
                # too made left turners stand 0.9 s longer on average.
                changed = True
                while changed:
                    changed = False
                    for q, f, mode in rev_claims:
                        if (mode == "forced" and q.a_out + m.length + m.min_gap > target and
                                q.a_in - m.min_gap >= h1 and
                                not self.in_zone(m, q.a_in, q.a_out) and
                                self.can_stop(m, q.a_in)):
                            target = min(target, q.a_in - m.min_gap)
                            decided_block = True
                            blocker = blocker or f
                            kept = []
                            for c in rev_claims:
                                if c[0].a_in < target:
                                    kept.append(c)
                                else:
                                    parked.append((c[1], m))
                            rev_claims = kept
                            self.stats["claim_unclear"] = self.stats.get("claim_unclear", 0) + 1
                            changed = True
                            break
            if (self.p.left_clear_stream and m.turn == "left" and target - m.front > 0.0 and
                    math.isfinite(target)):
                back = target
                if (m.stream_in - m.min_gap < back < m.stream_out + m.length + m.min_gap and
                        self.can_stop(m, m.stream_in)):
                    back = m.stream_in - m.min_gap
                for q, f in reversed(items):
                    if (f.turn == "through" and f.arm != m_arm and q.kind == "cross" and
                            q.a_in - m.min_gap < back < q.a_out + m.length + m.min_gap and
                            not self.in_zone(m, q.a_in, q.a_out) and self.can_stop(m, q.a_in)):
                        back = q.a_in - m.min_gap
                if back < target:
                    target = back
                    self.stats["stream_wait"] = self.stats.get("stream_wait", 0) + 1
                    kept = []
                    for c in rev_claims:
                        if c[0].a_in < target:
                            kept.append(c)
                        else:
                            parked.append((c[1], m))
                    rev_claims = kept
                    taken = [q for q in taken if q.a_in < target or
                             self.in_zone(m, q.a_in, q.a_out)]
            if target - m.front > 1.0:
                start_neighbours(m)
            for q, f, mode in rev_claims:
                edges.append([m, f, [q.swapped()], mode])
                first_over.setdefault(f.vid, []).append(m)
                if f.turn == "through" and m.turn == "left" and f.speed >= CLAIM_FOE_SPEED:
                    # Only a claim that makes a moving through vehicle
                    # brake takes the gap; going ahead of one standing
                    # still (held by something else) does not.
                    claimers.add(m.vid)
                if mode in ("forced", "group"):
                    self.stats[mode] += 1
                    self.forced_events.append((now, m.vid))
                    if claim_keys and (id(q), f.vid) in claim_keys:
                        if (id(q), f.vid) in held_keys:
                            # A claim held from an earlier tick: no new
                            # request, no creep cap.
                            self.stats["uturn_claim_held"] = (
                                self.stats.get("uturn_claim_held", 0) + 1)
                        else:
                            claim_used = True
                            self.stats["uturn_claim"] = self.stats.get("uturn_claim", 0) + 1
                            if f.turn == "right":
                                self.stats["uturn_claim_right"] = (
                                    self.stats.get("uturn_claim_right", 0) + 1)
                taken.append(q)
            granted = list(rev_claims) if cand_pairs else ()
            # D2: before the same-arm left-turn corridor with a blocked zone
            # ahead it holds there instead of creeping in (nothing is claimed).
            d2_wait = d2_hold < INF and math.isfinite(target) and target > d2_hold
            if d2_wait or (all_or_nothing and math.isfinite(target) and
                           (not creep or target < h1)):
                # Wait for the whole path (29/11/2026); under ``uturn_creep``
                # (04/12/2026) for the whole segment up to H1: ``target < h1``
                # means a segment zone is blocked. A U-turn crosses a
                # whole opposing stream (a car on SE/NW all of it): creeping
                # zone by zone like a left-turning motorbike left it standing
                # in the middle of that stream, holding the vehicles behind it
                # while the ones it waited for held it (the box locked for
                # 30-50 s at SE with 3000 veh/h). Like a SUMO minor link with
                # no waiting place inside the junction, it waits before its
                # first zone until every zone can be taken. Side effects of
                # ``zone_verdict`` on the zones it would have taken (a logit
                # draw recorded as accepted, a gap event) are kept: the
                # decision is re-evaluated next tick with the same draw.
                # Zones its body is already in (same-arm crossings at the
                # stop line) stay claimed.
                kept = [e for e in edges[n_edges0:] if e[3] == "in_zone"]
                del edges[n_edges0:]
                edges.extend(kept)
                del self.forced_events[n_forced0:]
                self.stats["forced"], self.stats["group"] = stats0
                for k in _CLAIM_STATS:
                    if k in claim_stats0:
                        self.stats[k] = claim_stats0[k]
                    else:
                        self.stats.pop(k, None)
                claim_used = False
                holding = {e[1].vid for e in kept}
                for vid, over in first_over.items():
                    if vid not in holding:
                        over[:] = [g for g in over if g is not m]
                taken = [q for q, _ in items if self.in_zone(m, q.a_in, q.a_out)]
                if d2_wait:
                    target = d2_hold
                    self.stats["uturn_corridor_hold"] = self.stats.get(
                        "uturn_corridor_hold", 0) + 1
                else:
                    hold_ahead = (hold if creep else wait_line) if m.front < (
                        hold if creep else wait_line) else INF
                    target = min(ahead[0].a_in, hold_ahead) - m.min_gap
                    self.stats["uturn_whole_path_wait"] = self.stats.get(
                        "uturn_whole_path_wait", 0) + 1
                undone = True
                granted = ()
            elif (m_uturn and (self.p.uturn_whole_path or creep) and not commit_now and
                    not led and not kdk and
                    not math.isfinite(target) and m.on_junction and ahead and
                    (not self.can_stop(
                        m,
                        min(ahead[0].a_in,
                            (hold if creep else wait_line) if m.front < (
                                hold if creep else wait_line) else INF),
                        m.decel) or (self.p.uturn_commit_entry and span is not None and
                                     m.front >= hold))):
                # The whole path is free this tick and it can no longer stop
                # comfortably before its first zone (C_A of MO_HINH_QUAY_DAU.md
                # section 11.5): it commits now, not only once its body is in
                # a zone of another arm. A foe appearing later at a further
                # zone would otherwise stop it in the middle of the stream.
                # ``uturn_commit_entry`` (experimental): also once its front is
                # past the start of the left-turn corridor, where it may not stand.
                commits.add(m.vid)
                self.stats["uturn_committed"] = self.stats.get("uturn_committed", 0) + 1
            elif (self.p.left_commit and m.turn == "left" and m.on_junction and not led and
                    not math.isfinite(target) and m.stream_in > -INF and
                    not self.can_stop(m, m.stream_in, m.decel)):
                commits.add(m.vid)
                self.stats["left_committed"] = self.stats.get("left_committed", 0) + 1
            if patience and not undone:
                # The patience rule let it through this tick (diagnostics).
                self.stats["uturn_patience"] = self.stats.get("uturn_patience", 0) + 1
            if m_uturn and uturn_v2:
                # EWT is frozen on the tick the answer turns to "go" and
                # released when it turns to "wait" (MO_HINH 8.2).
                if self._uturn_ewt_now is not None and not blocked_any:
                    ewt_store[m.vid] = self._uturn_ewt_now
                else:
                    ewt_store.pop(m.vid, None)
            if claim_on and (claim_used or (decided_block and math.isfinite(target))):
                # Creeping: a zone ahead is blocked (it stops before it) or it
                # takes one by a claim this tick (``uturn_creep_speed``).
                self.creep_caps[m.vid] = self.p.uturn_creep_speed
            for q, f, mode in granted:
                # The claims that survived this tick are held on the next one.
                if (m.vid, f.vid) in cand_pairs:
                    held_now.add((m.vid, f.vid))
            claimed.append((m, taken))
            if math.isfinite(target):
                self.stats["minor_wait"] += 1
                if target < stop[m.vid][0]:
                    stop[m.vid] = (target, 0.0)
                if blocker is not None:
                    decisions.append(PairDecision(blocker.vid, m.vid, None, "minor_wait"))
            else:
                self.stats["minor_gap"] += 1

        self._prev_claimers = claimers
        self._uturn_claims = held_now
        # Where the turning vehicles that wait for a gap stop, for the next step.
        self._minor_stops = {m.vid: stop[m.vid][0] for _, m in minor_waits}
        fixed = relations + body_waits if self.p.queue_in_loops else body_blocks
        ranks = {}               # one order of the vehicles for the passes below
        new_waits = len(minor_waits)
        self._release_blocked_minor_claims(edges, minor_waits, stop, relations,
                                           loop_goes, ranks, fixed)
        # A claim given back may close a loop with a decision, and a reversed decision
        # one with a claim: until neither changes anything (at most once per edge).
        while self._break_cycles(edges, fixed, claims=False, ranks=ranks,
                                 waiting=minor_waits[new_waits:]):
            self._release_blocked_minor_claims(edges, minor_waits, stop, relations,
                                               loop_goes, ranks, fixed)
        if self.p.release_loop_gaps:
            self._loop_gaps |= loop_goes

        merge_speed = {}      # id of an edge -> speed of the merging vehicle to follow

        def eval_edge(item):
            first, second, seen, reason = item
            target = INF
            for zs in seen:  # a_* on the second vehicle's path
                if first.back >= zs.b_out or second.back >= zs.a_out:
                    continue
                # When ``second`` may come: the zone is clear or, where the paths merge, it
                # can follow ``first`` along the common path.
                t_free = (self.gone(first, zs.b_in, zs.b_out, zs.kind, second.min_gap) +
                          self.follow_gap(second))
                merges = zs.kind == "merge" and self.p.merge_times
                if reason not in ("in_zone", "both_in_zone", "diverge", "clearing"):
                    if self.arrival(second, zs.a_in) >= t_free:
                        if not merges or self.arrival(second, zs.a_out) >= self.leave(
                                first, zs.b_out):
                            continue  # jmAdvance: cannot arrive before the zone is clear
                elif reason == "in_zone" and first.speed > 0.5:
                    t_second = self.arrival(second, zs.a_in)
                    if t_second >= self.leave(first, zs.b_out) + self.follow_gap(second):
                        continue
                # (23/12/2026: also when both are in the merge already. The second one used to
                # stop dead until the first had left the box: every car that came out of
                # a U-turn stopped the through stream for 2 s or more.)
                if (zs.kind == "merge" and self.p.merge_follow and first.speed > 0.5 and
                        reason in ("in_zone", "both_in_zone") and first.front >= zs.b_in):
                    behind, share = zs.a_out - (zs.b_out - first.back), 1.0
                    if self.p.merge_follow_body:
                        touch, share = self._behind_body(second, first, zs.a_in, zs.a_out)
                        if touch is not None:
                            # Not in the way yet, but it is coming: wait before the zone.
                            behind = min(behind, touch) if touch < INF else zs.a_in
                    clear = reason == "in_zone" or behind >= second.front
                    behind -= second.min_gap
                    if behind > zs.a_in - second.min_gap and clear:
                        if behind < target:
                            target = behind
                            merge_speed[id(item)] = first.speed * share
                        continue
                if merges and first.speed > 0.5 and reason not in ("both_in_zone", "clearing"):
                    # Further from the merge than the rear of ``first``: it follows ``first``
                    # as if both were on the common path already.
                    behind = zs.a_in - (zs.b_in - first.back) - second.min_gap
                    if second.front <= behind:
                        if behind < target:
                            target = behind
                            merge_speed[id(item)] = first.speed
                        continue
                if zs.a_in - second.min_gap <= target:
                    target = zs.a_in - second.min_gap
                    merge_speed.pop(id(item), None)
                    if self.p.adapt_speed and first.speed > 0.5:
                        speed = self._passing_speed(second, target, t_free)
                        if speed > 0.0:
                            merge_speed[id(item)] = min(speed, first.speed) if merges else speed
            return target

        base_stop = dict(stop)
        edge_targets = [eval_edge(it) for it in edges]
        for item, target in zip(edges, edge_targets):
            if target < stop[item[1].vid][0]:
                stop[item[1].vid] = (target, merge_speed.get(id(item), 0.0))
        # Box rule: a green vehicle never stops with its body inside a zone
        # that a vehicle left over from the previous phase still has to cross.
        leftovers = [c for c in agents if self.clearing(c) and not c.passive]

        def apply_box_rule(subset=None, count_stats=True):
            pulled = {}
            if not leftovers:
                return pulled
            for g in agents:
                if subset is not None and g.vid not in subset:
                    continue
                if g.passive or self.clearing(g) or not math.isfinite(stop[g.vid][0]):
                    continue
                zs = [q for c in leftovers if c.arm != g.arm
                      for q in uncleared(g, c) if g.front <= q.a_in]
                if not zs:
                    continue
                orig_target, spd = stop[g.vid]
                target = orig_target
                for q in sorted(zs, key=lambda q: -q.a_in):
                    if q.a_in - g.min_gap < target < q.a_out + g.length + g.min_gap:
                        target, spd = q.a_in - g.min_gap, 0.0
                        if count_stats:
                            self.stats["box_rule"] += 1
                if target < orig_target:
                    stop[g.vid] = (target, spd)
                    pulled[g.vid] = target
            return pulled

        pulled_back = apply_box_rule()
        if pulled_back:
            # A green vehicle pulled back behind a leftover's zone cannot keep
            # ahead/forced/group/weave claims beyond that new stop point.
            drop_idx = {
                i for i, it in enumerate(edges)
                if it[3] in ("ahead", "forced", "group", "weave")
                and it[0].vid in pulled_back
                and min(q.b_in for q in it[2]) >= pulled_back[it[0].vid]
            }
            if drop_idx:
                affected = {edges[i][1].vid for i in drop_idx}
                for vid in affected:
                    stop[vid] = base_stop[vid]
                kept_pairs = [(it, t) for i, (it, t) in enumerate(zip(edges, edge_targets))
                              if i not in drop_idx]
                edges[:] = [it for it, _ in kept_pairs]
                edge_targets = [t for _, t in kept_pairs]
                for it, target in kept_pairs:
                    if it[1].vid in affected and target < stop[it[1].vid][0]:
                        stop[it[1].vid] = (target, merge_speed.get(id(it), 0.0))
                apply_box_rule(subset=affected, count_stats=False)
        for item, target in zip(edges, edge_targets):
            if math.isfinite(target):
                first, second, seen, reason = item
                self.stats[reason] = self.stats.get(reason, 0) + 1
                decisions.append(PairDecision(first.vid, second.vid, seen[0], reason))
        if self.p.left_keep_clear:
            self._keep_left_clear(agents, pending, edges, edge_targets, stop,
                                  uncleared, decisions, minor_waits + parked)
        if pending_box_checks:
            for g, c, seen_g in pending_box_checks:
                clear_need = max(q.a_out for q in seen_g) + g.length + g.min_gap
                if g.vid in self.clearing_holds or stop[g.vid][0] <= clear_need:
                    # Would stall before clearing every shared zone with c: hold
                    # at the stop line instead of stopping inside the box.
                    self.clearing_holds[g.vid] = min(
                        c.speed, self.clearing_holds.get(g.vid, INF))
                    target = min(stop[g.vid][0],
                                 min(q.a_in - g.min_gap for q in seen_g))
                    if target < stop[g.vid][0]:
                        stop[g.vid] = (target, 0.0)
                    self.stats["clearing"] = self.stats.get("clearing", 0) + 1
                    decisions.append(PairDecision(c.vid, g.vid, seen_g[0], "clearing"))
                elif g.vid not in pending_ids:
                    swapped = [q.swapped() for q in seen_g]
                    target = INF
                    for zs in swapped:
                        if g.back >= zs.b_out or c.back >= zs.a_out:
                            continue
                        if (self.arrival(c, zs.a_in) >= self.follow_gap(c) +
                                self.gone(g, zs.b_in, zs.b_out, zs.kind, c.min_gap)):
                            continue
                        target = min(target, zs.a_in - c.min_gap)
                    if target < stop[c.vid][0]:
                        stop[c.vid] = (target, 0.0)
                    self.stats["weave"] += 1
                    if math.isfinite(target):
                        decisions.append(PairDecision(g.vid, c.vid, swapped[0], "weave"))
        holds = {}
        for (first, second, _, _), target in zip(edges, edge_targets):
            if math.isfinite(target):
                holds.setdefault(second.vid, []).append((target, first.vid, first.arm, first.turn))
        for first, second in minor_waits:
            holds.setdefault(second.vid, []).append(
                (stop[second.vid][0], first.vid, first.arm, first.turn))
        self._holds = holds
        self._prev_hard_held = {
            e[1].vid for e in edges
            if e[3] in ("in_zone", "both_in_zone", "clearing", "cannot_stop")
        }
        if ring_on:
            self._diverge_ring_update(diverge_holds, ring_seen, edges, edge_targets,
                                      minor_waits, body_blocks, agents, by_id, now)
        self.last_decisions = decisions
        if self.retarget_requests:
            # Only a U-turner that is held this very tick: one whose zones just
            # cleared goes (its hold clock still runs while it is slow).
            self.retarget_requests = {vid for vid in self.retarget_requests
                                      if stop[vid][0] < INF}
        self._bh_ctx = None
        if b_new:
            commits.update(b_new)
        return stop, commits

    def _keep_left_clear(self, agents, pending, edges, edge_targets, stop,
                         uncleared, decisions, minor_waits):
        """Stopping traffic leaves the paths of a crossing left group open.

        A left-turn group *crosses* a stream when one of its members holds a
        through or right-turn vehicle this tick (it stands in that vehicle's
        zone, or claimed a zone ahead of it). Every other member of the
        group (same connector, inside the junction, not yet committed) still
        has to cross. A through or right-turn vehicle that stops anyway
        must not stand with its body in the path of such a member: like the
        box rule for leftovers, its stop moves back before that zone when it
        can still brake for it. The member then finds the vehicle standing
        before its path (held by the group) and goes on, so the whole group
        clears, the riders on the outside of the turn too, instead of the
        stream moving up into the gaps between the paths and pinning them.
        Only members that could go once that stream stops count: a member
        behind a standing body, or waiting for a vehicle of another stream,
        is not protected (the stream would stand for nothing).
        """
        crossing = set()
        for (first, second, _, _), target in zip(edges, edge_targets):
            if (math.isfinite(target) and first.turn == "left" and
                    second.turn != "left" and first.arm != second.arm):
                crossing.add(first.corridor)
        if not crossing:
            return
        waiting = [c for c in pending if c.turn == "left" and c.corridor in crossing
                   and c.on_junction and not c.passive and not c.stalled]
        if not waiting:
            return
        holders = {}
        for f, m in minor_waits:
            holders.setdefault(m.vid, set()).add((f.arm, f.turn))
        for first, second, _, _ in edges:
            holders.setdefault(second.vid, set()).add((first.arm, first.turn))
        for g in agents:
            if g.turn == "left" or g.passive or self.clearing(g):
                continue
            target, spd = stop[g.vid]
            if not math.isfinite(target) or spd >= 0.5:
                # Free, or only following a leader that moves on: not held.
                continue
            stream = (g.arm, g.turn)
            zs = [(q, c) for c in waiting if c.arm != g.arm and
                  holders.get(c.vid, set()) <= {stream}
                  for q in uncleared(g, c) if g.front <= q.a_in]
            if not zs:
                continue
            orig = target
            held_for = None
            for q, c in sorted(zs, key=lambda it: -it[0].a_in):
                if (q.a_in - g.min_gap < target < q.a_out + g.length + g.min_gap and
                        self.can_stop(g, q.a_in)):
                    target, spd, held_for = q.a_in - g.min_gap, 0.0, (q, c)
            if target < orig:
                stop[g.vid] = (target, spd)
                q, c = held_for
                self.stats["keep_clear"] = self.stats.get("keep_clear", 0) + 1
                decisions.append(PairDecision(c.vid, g.vid, q, "keep_clear"))

    def _update_group_claims(self, pending, edges, now):
        """Left-turn groups that hold a gap in the opposing stream.

        A group is a chain of pending left turners of one connector whose
        fronts and lateral positions are within ``group_gap`` of the next
        member (as the front row in ``start_neighbours``), heavy vehicles
        excluded. A claim starts when a group of two or more holds the gap:
        one member stands in the conflict zone of a green through vehicle
        moving at ``CLAIM_FOE_SPEED`` or more, or claimed a zone ahead of
        such a vehicle on the previous tick. The claim then
        sticks to its members, and to riders that join the chain, until
        ``group_claim_window`` seconds after it started; it does not lapse
        when the front riders have passed. A rider whose claim ran out may
        not start or join another for the same time: the stream gets its
        turn. (Letting members still rolling through the stream keep the
        claim past the window halved the remaining cases of a group waiting
        for a fast vehicle, but raised the standing time of green through
        vehicles by 30-60 % in a 6-seed sweep, 29/11/2026.) Sets
        ``_group_go``.
        """
        window = self.p.group_claim_window
        previous = getattr(self, "_group_since", {})
        expired = getattr(self, "_group_expired", {})
        self._group_since = {}
        self._group_go = set()
        if window <= 0.0:
            return
        expired = {vid: t for vid, t in expired.items() if now - t < window}
        self._group_expired = expired
        lefts = [m for m in pending if m.turn == "left" and m.units is None]
        if not lefts:
            return
        holding = set(getattr(self, "_prev_claimers", ()))
        for first, second, _, reason in edges:
            if (reason == "in_zone" and first.turn == "left" and
                    second.turn == "through" and second.arm_green and
                    second.speed >= CLAIM_FOE_SPEED):
                holding.add(first.vid)
        if not previous and not holding.intersection(m.vid for m in lefts):
            return
        gap = self.p.group_gap
        by_corridor = {}
        for m in lefts:
            by_corridor.setdefault(m.corridor, []).append(m)
        for members in by_corridor.values():
            unseen = set(range(len(members)))
            while unseen:
                todo = [unseen.pop()]
                group = []
                while todo:
                    i = todo.pop()
                    group.append(members[i])
                    a = members[i]
                    for j in tuple(unseen):
                        b = members[j]
                        if (abs(a.front - b.front) <= gap and
                                abs(a.connector_shift - b.connector_shift) <= gap):
                            unseen.discard(j)
                            todo.append(j)
                starts = [previous[g.vid] for g in group if g.vid in previous]
                if starts:
                    since = min(starts)
                elif (len(group) >= 2 and
                      any(g.vid in holding and g.vid not in expired for g in group)):
                    since = now
                else:
                    continue
                for g in group:
                    if g.vid in expired:
                        continue
                    if now - since <= window:
                        self._group_since[g.vid] = since
                        self._group_go.add(g.vid)
                    else:
                        expired[g.vid] = now

    @staticmethod
    def _follow_edges(agents):
        """(follower, leader) for every vehicle standing behind another body.

        A queue is a wait as well: a vehicle stopped right behind a leader
        will not pass before that leader moves. Without these the wait-for
        graph misses rings such as through car A holds for left turner B in
        its zone, B holds for through motorbike C in the next zone, and C
        stands behind A (seed 3, 125 % demand: 51 vehicles locked)."""
        cell = 6.0
        grid = {}
        for g in agents:
            if g.xy is None:
                continue
            grid.setdefault((int(g.xy[0] // cell), int(g.xy[1] // cell)), []).append(g)
        out = []
        for s in agents:
            if not s.stalled or s.xy is None or s.heading is None:
                continue
            hx, hy = s.heading
            cx, cy = int(s.xy[0] // cell), int(s.xy[1] // cell)
            best, best_along = None, INF
            for gx in range(cx - 2, cx + 3):
                for gy in range(cy - 2, cy + 3):
                    for g in grid.get((gx, gy), ()):
                        if g is s:
                            continue
                        dx, dy = g.xy[0] - s.xy[0], g.xy[1] - s.xy[1]
                        along = dx * hx + dy * hy
                        if along <= 0.0 or along >= best_along:
                            continue
                        reach = (s.length + g.length) / 2.0 + s.min_gap + 2.0
                        if along > reach:
                            continue
                        if abs(dx * hy - dy * hx) > s.half_width + g.half_width + 0.2:
                            continue
                        if s.corridor == g.corridor and JunctionNegotiator.laterally_apart(s, g, margin=0.105):
                            continue
                        best, best_along = g, along
            if best is not None:
                out.append((s, best))
        return out

    @staticmethod
    def _components(waits):
        """Strongly connected components (Tarjan) of a wait-for graph
        ``{held vid: [holder vid, ...]}``: ``{vid: number of its component}``.
        A hold lies on a waiting loop if and only if both its vehicles are in
        one component."""
        index, low, component, stack = {}, {}, {}, []
        number = 0
        for root in list(waits):
            if root in index:
                continue
            index[root] = low[root] = len(index)
            stack.append(root)
            work = [(root, iter(waits[root]))]
            while work:
                node, children = work[-1]
                child = None
                for nxt in children:
                    if nxt not in index:
                        child = nxt
                        break
                    if nxt not in component and index[nxt] < low[node]:
                        low[node] = index[nxt]
                if child is not None:
                    index[child] = low[child] = len(index)
                    stack.append(child)
                    work.append((child, iter(waits.get(child, ()))))
                    continue
                work.pop()
                if work and low[node] < low[work[-1][0]]:
                    low[work[-1][0]] = low[node]
                if low[node] == index[node]:
                    while True:
                        member = stack.pop()
                        component[member] = number
                        if member == node:
                            break
                    number += 1
        return component

    @staticmethod
    def _walk_loops(waits, open_loop):
        """Depth-first walk over ``{held vid: [(holder vid, hold), ...]}``. For every
        hold that closes a loop with the current path, ``open_loop(path, holds)``
        gets the vehicles of that loop and its holds; the walk ends with True as
        soon as it returns True (it changed the graph)."""
        state = {}
        for root in list(waits):
            if state.get(root) is not None:
                continue
            path, holds = [root], []
            work = [iter(waits.get(root, ()))]
            state[root] = 1
            while path:
                step = next(work[-1], None)
                if step is None:
                    state[path.pop()] = 2
                    work.pop()
                    if holds:
                        holds.pop()
                    continue
                nxt, hold = step
                if state.get(nxt) == 1:
                    start = path.index(nxt)
                    if open_loop(path[start:], holds[start:] + [hold]):
                        return True
                elif state.get(nxt) is None:
                    state[nxt] = 1
                    path.append(nxt)
                    holds.append(hold)
                    work.append(iter(waits.get(nxt, ())))
        return False

    @staticmethod
    def _longest_held(ag):
        """Sort key: the vehicle held longest first, then the one furthest on."""
        return (-ag.hold_time, -ag.front, ag.vid)

    def _go_order(self, edges, relations):
        """``{vid: place}``: an order of the vehicles that agrees with the fixed
        relations (``FIXED_REASONS`` and ``relations``): whoever is held by one
        comes after its holder. Where they leave the choice open, the vehicle held
        longest comes first. Vehicles on a loop of fixed relations, which no
        order can satisfy, are placed next to each other."""
        key, fixed = {}, {}
        for first, second, _, reason in edges:
            key[first.vid] = self._longest_held(first)
            key[second.vid] = self._longest_held(second)
            if reason in FIXED_REASONS:
                fixed.setdefault(second.vid, []).append(first.vid)
        for blocked, blocker in relations:
            for vid in (blocked, blocker):
                key.setdefault(vid, (0.0, INF, vid))
            fixed.setdefault(blocked, []).append(blocker)
        component = self._components(fixed)
        members = {}
        for vid in key:
            members.setdefault(component.get(vid, vid), []).append(vid)
        needs = {c: set() for c in members}
        frees = {c: [] for c in members}
        for held, holders in fixed.items():
            for holder in holders:
                c, d = component[held], component[holder]
                if c != d and d not in needs[c]:
                    needs[c].add(d)
                    frees[d].append(c)
        ready = [(min(key[v] for v in vids), str(c), c) for c, vids in members.items()
                 if not needs[c]]
        heapq.heapify(ready)
        place = {}
        while ready:
            c = heapq.heappop(ready)[2]
            for vid in sorted(members[c], key=key.get):
                place[vid] = len(place)
            for d in frees[c]:
                needs[d].discard(c)
                if not needs[d]:
                    heapq.heappush(ready, (min(key[v] for v in members[d]), str(d), d))
        return place

    def _release_blocked_minor_claims(self, edges, minor_waits, stop, relations=(),
                                      goes=(), ranks=None, fixed=None):
        """Give back every claim that lies on a waiting loop.

        The minor gate runs after ``_break_cycles`` and lets a turning vehicle
        take conflict zones one by one ("ahead", "forced", "group"). A minor
        that is then held before a *later* zone keeps the foes of the zones
        it took waiting although it is not moving. When those foes are, in
        turn, what the minor waits for (through physical in-zone edges) the
        junction locks for good, e.g. after a long green: leftover through
        vehicles wait for a right turner that waits for them. In such a loop
        the minor gives the zone back: the foe goes, the minor holds before
        the zone it has not entered yet.

        The graph holds the pair decisions, the gap waits of the minors and the
        ``relations`` ``(held vid, holder vid)``: queues, diverging leaders and
        body contacts. A depth-first walk gives back the first
        claim of each loop it meets. (22/12/2026) It can miss a loop that shares
        vehicles with another one, so afterwards every claim whose two vehicles
        are in one strongly connected component, i.e. that still lies on a loop,
        is given back as well, the one whose foe has been held longest first.

        The gap waits left on a loop whose foe stands are noted in ``_loop_gaps``:
        that foe is held, in the end, for the minor, which goes from the next
        step on (``release_loop_gaps``).

        ``goes`` are the pairs ``(minor vid, foe vid)`` that go for this reason now.
        (23/12/2026) Such a claim is kept, even on a loop, if the minor comes before
        the foe in the order ``ranks`` (``_go_order`` with the relations ``fixed``,
        made when first needed): given back, its gap wait would close the same loop
        again. Every loop holds a vehicle for one that comes after it, so without a
        loop of fixed relations no loop of standing vehicles lasts for two steps.
        """
        if ranks is None:
            ranks = {}

        def kept(claim):
            if (claim[0].vid, claim[1].vid) not in goes:
                return False
            if not ranks:
                ranks.update(self._go_order(edges, relations if fixed is None else fixed))
            return ranks[claim[0].vid] < ranks[claim[1].vid]

        def give_back(claim):
            minor, foe, zones = claim[0], claim[1], claim[2]
            edges[:] = [e for e in edges if e is not claim]
            hold = min(z.b_in for z in zones) - minor.min_gap
            if hold < stop[minor.vid][0]:
                stop[minor.vid] = (hold, 0.0)
                edges[:] = [e for e in edges
                            if not (e[0] is minor and e[3] in ("ahead", "forced", "group")
                                    and min(q.b_in for q in e[2]) >= hold)]
            minor_waits.append((foe, minor))
            self.stats["claim_released"] = self.stats.get("claim_released", 0) + 1

        def open_loop(_, holds):
            for item in holds:
                if item is not None and item[3] in CLAIM_REASONS and not kept(item):
                    give_back(item)
                    return True
            # No claim to give back: the loop is held by bodies in zones. After
            # ``squeeze_after`` the vehicle held longest for such a body edges
            # on (the body guard still keeps the bodies apart).
            stuck = [c for c in holds
                     if c is not None and (
                         c[3] in ("in_zone", "both_in_zone") or
                         (c[3] == "clearing" and c[0].hold_time >= self.p.squeeze_after))
                     and c[0].speed < 0.5 and c[1].speed < 0.5
                     and c[1].hold_time >= self.p.squeeze_after]
            if not stuck:
                return False
            longest = min(stuck, key=lambda it: (self._longest_held(it[1]), it[0].vid))
            edges[:] = [e for e in edges if e is not longest]
            self.stats["squeeze_ring"] = self.stats.get("squeeze_ring", 0) + 1
            return True

        for _ in range(len(edges) + 1):
            waits = {}
            for item in edges:
                waits.setdefault(item[1].vid, []).append((item[0].vid, item))
            for foe, minor in minor_waits:
                waits.setdefault(minor.vid, []).append((foe.vid, None))
            for blocked, blocker in relations:
                waits.setdefault(blocked, []).append((blocker, None))
            if self._walk_loops(waits, open_loop):
                continue
            component = self._components(
                {held: [holder for holder, _ in holders] for held, holders in waits.items()})
            claims = [item for item in edges if item[3] in CLAIM_REASONS and
                      component[item[0].vid] == component[item[1].vid] and not kept(item)]
            if not claims:
                if self.p.release_loop_gaps:
                    self._loop_gaps = {
                        (minor.vid, foe.vid) for foe, minor in minor_waits
                        if foe.speed < 0.5 and component[foe.vid] == component[minor.vid]}
                return
            give_back(min(claims, key=lambda it: (self._longest_held(it[1]), it[0].vid)))
            self.stats["claim_completion"] = self.stats.get("claim_completion", 0) + 1

    def _diverge_ring_update(self, holds, seen, edges, edge_targets, minor_waits,
                             body_blocks, agents, by_id, now):
        """Wait rings that pass through a ``diverge`` hold (07/12/2026,
        ``diverge_ring_release``).

        A diverge hold is a stop entry and a PairDecision, never an item of
        ``edges``, so ``_break_cycles`` and ``_release_blocked_minor_claims``
        cannot see a ring through it (seed 6, tick 2626 to 3208: SE U-turn car
        1526 held behind left car 1646, 1646 body-blocked by left car 1528 at
        the head of the queue, 1528 waiting for the NW through vehicles 1690,
        1724, 1685, which yield to 1526 in its zone; nothing resolved it until
        ``jam_timeout`` deleted 1528). Called at the end of ``decide`` with the
        diverge holds of this tick as (follower, leader) vids. For every hold
        whose follower stands (speed < 0.5) the "waits for" graph is searched
        (bounded) from the leader for the follower: ``edges`` with a finite stop
        target (second waits for first), ``minor_waits``, ``body_blocks``, the
        queue edges of ``_follow_edges`` and the holds themselves. A pair that
        stays in such a ring for ``squeeze_after`` s is released: from the next
        tick the diverge branch skips it, and the follower is limited by the
        simulator's body guard only (``stats["diverge_ring_release"]``). The
        timer of a pair that is not in a ring this tick is dropped; a released
        pair is forgotten when the diverge branch no longer evaluates it (a
        vehicle gone, the paths cleared). Returns the pairs released now.
        """
        keep = {}
        for key in seen:
            keep[key] = True
        since_old = self.__dict__.get("_diverge_ring_since") or {}
        since = {}
        newly = []
        cands = []
        if holds:
            done = set()
            for foll, lead in holds:
                if (foll, lead) in done:
                    continue
                done.add((foll, lead))
                ag = by_id.get(foll)
                if ag is not None and ag.speed < 0.5:
                    cands.append((foll, lead))
        if cands:
            waits = {}
            for (first, second, _, _), target in zip(edges, edge_targets):
                if math.isfinite(target):
                    waits.setdefault(second.vid, []).append(first.vid)
            for foe, minor in minor_waits:
                waits.setdefault(minor.vid, []).append(foe.vid)
            for blocked, blocker in body_blocks:
                waits.setdefault(blocked, []).append(blocker)
            follow = getattr(self, "_last_follow", None)
            if follow is None:
                follow = [(s.vid, g.vid) for s, g in self._follow_edges(agents)] if agents else []
            for follower, leader in follow:
                waits.setdefault(follower, []).append(leader)
            for foll, lead in holds:
                waits.setdefault(foll, []).append(lead)
            squeeze = self.p.squeeze_after
            for foll, lead in cands:
                # Is the follower reachable from the leader (leader waits, in
                # the end, for the follower it is holding back)? Bounded search.
                reached, queue, found = {lead}, [lead], False
                while queue and len(reached) <= 256 and not found:
                    node = queue.pop()
                    for nxt in waits.get(node, ()):
                        if nxt == foll:
                            found = True
                            break
                        if nxt not in reached:
                            reached.add(nxt)
                            queue.append(nxt)
                if not found:
                    continue
                self.stats["diverge_ring_ticks"] = self.stats.get("diverge_ring_ticks", 0) + 1
                key = (foll, lead)
                t0 = since_old.get(key, now)
                if now - t0 >= squeeze - 1e-9:
                    pair = (foll, lead) if foll < lead else (lead, foll)
                    if pair not in keep:
                        keep[pair] = True
                        newly.append(pair)
                        self.stats["diverge_ring_release"] = self.stats.get(
                            "diverge_ring_release", 0) + 1
                else:
                    since[key] = t0
        self._diverge_ring_since = since
        self._diverge_released = keep
        return newly

    def _break_cycles(self, edges, relations=(), claims=True, ranks=None, waiting=()):
        """Open the waiting loops; return the number of changes.

        ``relations``: ``(held vid, holder vid)`` pairs that no decision can change
        (bodies in the way, queues, leaders on diverging paths).

        1. A loop of fixed relations alone (``FIXED_REASONS``, ``relations``) has
           no decision to change. If it holds two standing vehicles in one zone,
           one of them for ``squeeze_after`` s, that vehicle edges on: its hold
           is deleted, the longest one first (the body guard still keeps the
           bodies apart).
        2. The vehicles are placed in an order that agrees with the fixed
           relations and otherwise puts the one held longest first
           (``_go_order``). In a loop, the decision that makes a vehicle wait for
           one that comes after it is reversed, the one whose held vehicle has
           waited longest if there are several. A depth-first walk finds the
           loops one by one; it can miss a loop that shares vehicles with another
           one, so afterwards every such decision whose two vehicles are in one
           strongly connected component, i.e. that still lies on a loop, is
           reversed as well.

        Each hold is deleted or reversed at most once. Every loop that is left
        contains a fixed relation that lies on a loop of fixed relations: if
        those have no loop, no loop is left at all (22/12/2026; before, the
        reversed decision was that of the vehicle held longest in the loop,
        whether or not a fixed relation held it as well, and could close
        another loop).

        ``claims=False`` leaves claims alone (``_release_blocked_minor_claims``
        gives them back). A reversed ``weave`` is the right of way of the
        leftover (``clearing``). ``ranks``: the order of step 2, shared with
        ``_release_blocked_minor_claims`` and made when first needed. ``waiting``:
        ``(foe, minor)`` of the claims given back; they close loops too.
        """
        changes = 0
        for _ in range(len(edges) + 1):
            waits = {}
            for item in edges:
                if item[3] in FIXED_REASONS:
                    waits.setdefault(item[1].vid, []).append(item[0].vid)
            for blocked, blocker in relations:
                waits.setdefault(blocked, []).append(blocker)
            component = self._components(waits)
            stuck = [item for item in edges
                     if item[3] in ("in_zone", "both_in_zone") and
                     component[item[0].vid] == component[item[1].vid] and
                     item[0].speed < 0.5 and item[1].speed < 0.5 and
                     item[1].hold_time >= self.p.squeeze_after]
            if not stuck:
                break
            longest = min(stuck, key=lambda it: (self._longest_held(it[1]), it[0].vid))
            edges[:] = [e for e in edges if e is not longest]
            self.stats["squeeze"] = self.stats.get("squeeze", 0) + 1
            changes += 1
        place = {} if ranks is None else ranks

        def against(item):
            return (item is not None and item[3] not in FIXED_REASONS and
                    (claims or item[3] not in CLAIM_REASONS) and
                    place[item[1].vid] < place[item[0].vid])

        def reverse(items):
            e = min(items, key=lambda it: (self._longest_held(it[1]), place[it[0].vid]))
            e[0], e[1] = e[1], e[0]
            e[2] = [q.swapped() for q in e[2]]
            e[3] = "clearing" if e[3] == "weave" else "deadlock_break"
            self.stats["deadlock_break"] += 1

        def open_loop(_, holds):
            if not place:
                place.update(self._go_order(edges, relations))
            wrong = [item for item in holds if against(item)]
            if wrong:
                reverse(wrong)
            return bool(wrong)

        for _ in range(len(edges) + 1):
            waits = {}
            for item in edges:
                waits.setdefault(item[1].vid, []).append((item[0].vid, item))
            for blocked, blocker in relations:
                waits.setdefault(blocked, []).append((blocker, None))
            for foe, minor in waiting:
                waits.setdefault(minor.vid, []).append((foe.vid, None))
            if self._walk_loops(waits, open_loop):
                changes += 1
                continue
            if not place:
                break                    # the walk met no loop at all
            component = self._components(
                {held: [holder for holder, _ in holders] for held, holders in waits.items()})
            wrong = [item for item in edges if against(item) and
                     component[item[0].vid] == component[item[1].vid]]
            if not wrong:
                break
            reverse(wrong)
            self.stats["loop_completion"] = self.stats.get("loop_completion", 0) + 1
            changes += 1
        return changes


# ---------------------------------------------------------------------------
# Adapter for python_sim.LeVanLuongSimulator (safe mode)
# ---------------------------------------------------------------------------

class _SimulatorZoneMap(ZoneMap):
    def __getstate__(self):
        # SimulatorAdapter._sample uses immutable road geometry and the band
        # encoded in the movement ID. A resumed worker rebuilds these tables.
        return dict(vars(self), _cache={}, _oriented={}, _samples={})


class SimulatorAdapter:
    """Builds agents from a ``LeVanLuongSimulator`` and publishes, per tick,

    * ``sim._junction_grants``: approach vehicles allowed to cross the stop line
      (they may enter and wait inside the junction, like SUMO internal junctions);
    * ``sim._junction_stop``: ``{creation_id: route coordinate}`` that the
      vehicle's *front* must not pass this tick.
    """

    def __init__(self, sim, params: NegotiationParams | None = None,
                 lateral_margin=None, sample_step=0.5, group_window=12.0):
        self.sim = sim
        self.group_window = float(group_window)
        self.sample_step = float(sample_step)
        if isinstance(params, dict):
            params = NegotiationParams(**params)
        given = NegotiationParams() if params is None else params
        self.zone_map = _SimulatorZoneMap(
            self._sample, moto_margin=(given.zone_margin_moto if lateral_margin is None
                                       else lateral_margin),
            lateral_margin=given.zone_margin if lateral_margin is None else lateral_margin)
        self.negotiator = JunctionNegotiator(self.zone_map, params)
        self.negotiator.seed = int(getattr(sim, "seed", 0))
        self.negotiator.left_bands = self.left_corridor_bands
        self._left_bands_cache: dict[str, tuple[str, ...]] = {}
        self.wait: dict[int, float] = {}
        self.hold: dict[int, float] = {}
        self.commit: dict[int, float] = {}
        self._seam_off: dict[int, float] = {}
        self._conflict_held: set[int] = set()
        self.hard_caps = 0
        self.creep_min = 0.2
        # A green vehicle within this distance (plus its length) of its wait
        # point inside the junction counts as waiting there.
        self.advance_min = 4.0
        # Upper bound of the corner sweep of a car body (m). The actual sweep
        # is computed per path from its curvature (``_sweep``): a straight
        # through path has none, a tight right turn up to this bound.
        self.sweep_car = 0.75
        self.sweep_moto = 0.0
        # Upper bound of the band widening of a two-axle heavy vehicle (m),
        # see ``_rigid_band``.
        self.sweep_heavy = 2.5
        self._rigid_band_cache: dict[tuple, tuple[float, float]] = {}
        self._sweep_cache: dict[tuple[str, int], float] = {}
        self._stream_cache = {}
        self.box_clear = self.negotiator.p.box_clear
        self.filter_enabled = True
        self.filter_cooldown = 1.0
        # Lach starts only while the bike still rolls (m/s, 29/11/2026): the
        # simulator ties lateral progress to forward motion.
        self.filter_min_speed = 1.0
        self.row_moves = 0
        self.filter_moves = 0
        # Evasion bookkeeping: gap events of through leaders facing a left
        # turner (first time seen), and manoeuvres actually performed.
        self._evade_seen: set[tuple[str, str]] = set()
        self.evade_gap_events = {"moto": 0, "car": 0, "heavy": 0}
        self.evade_events: list[tuple] = []  # (time, vid, kind, motorbike, sublanes)
        # The same records when the vehicle evaded is a U-turner (29/11/2026),
        # kept apart so the left-turn shares compared with Vu & Shimizu stay
        # unchanged. ``filter_moves_uturn`` counts lateral moves of U-turners,
        # ``filter_moves_through`` those of through riders (stalled lach and
        # through rows, 28/11/2026); ``filter_moves`` counts every move.
        self.evade_gap_events_uturn = {"moto": 0, "car": 0, "heavy": 0}
        self.evade_events_uturn: list[tuple] = []
        # Left-turning motorbikes that ride around a standing or creeping
        # U-turner of their arm (05/12/2026, ``uturn_creep_claim``): gap events
        # (first time seen) and manoeuvres, kept apart as well.
        self.evade_gap_events_left_uturn = 0
        self.evade_events_left_uturn: list[tuple] = []
        # Left-turning motorbikes that move to a free sublane beside a standing
        # U-turner of their arm (05/12/2026, ``uturn_left_shift``): the pairs
        # (rider, U-turner) already served, and the moves, as
        # (time, rider id, U-turner id, sublanes, metres before the line).
        self._left_shift_seen: set[tuple[str, str]] = set()
        self.left_shift_events: list[tuple] = []
        self.filter_moves_uturn = 0
        self.filter_moves_through = 0
        self.overtakes = 0  # moves started by ``_overtake``

    def _still_opposed(self, sim, v):
        """Whether the through stream that a turning vehicle in the box crosses goes on
        after the green of the vehicle has ended (split plan, ``clearing_new_window``).
        It then keeps yielding. Before, it became a leftover with priority: riders who
        waited for a gap at the end of the NW left-turn green all started in front of the
        SE platoon, 20 s into its green (23/12/2026)."""
        if (not self.negotiator.p.clearing_new_window or v.maneuver not in ("left", "uturn") or
                v.position + v.length / 2.0 <= v.approach_end or
                getattr(sim, "signal_plan", "two_phase") != "split_hdt"):
            return False
        facing = OPPOSITE[v.arm]
        if not sim._movement_is_green(facing, "through"):
            return False
        _, t, g0, _, _, _, _, _, _ = sim._head_cycle_time(sim._signal_head_id(facing, "through"))
        return t - g0 > self.negotiator.p.clearing_new_window

    @staticmethod
    def _green_age(sim, v, green):
        if not green or getattr(sim, "signal_plan", "two_phase") != "split_hdt":
            return INF
        head = sim._signal_head_id(v.arm, v.maneuver)
        _, t, g0, _, _, _, _, _, _ = sim._head_cycle_time(head)
        return max(0.0, t - g0)

    def _sample(self, movement_id):
        if "#" in movement_id:
            # Continuous lateral band: "<connector>#<centre shift>:<half width>".
            base, spec = movement_id.split("#", 1)
            shift, half_width = (float(x) for x in spec.split(":"))
        else:
            base, spec = movement_id.split("@", 1)
            lane, occupied = (int(x) for x in spec.split(":"))
            shift = (lane + (occupied - 1) / 2.0) * SUBLANE_WIDTH
            half_width = self.sim._half_width_by_occupied[occupied]
        road = self.sim._geometry_roads[base]
        n = max(2, int(math.ceil(road.length / self.sample_step)) + 1)
        s = np.linspace(0.0, road.length, n)
        pts = np.array([(p.x, p.y) for p in (road.pose(float(x), shift) for x in s)])
        return PathSample(pts, s, half_width, road.length)

    def left_corridor_bands(self, arm):
        """Movement ids (sublane bands) of the same-arm left-turn corridor of
        ``arm``: every sublane, for a motorbike and for a car body, as
        ``_band_path`` would name the band of a vehicle that drives it. The
        negotiator takes the end of the U-turn's shared zones with them
        (``JunctionNegotiator._left_span``, 04/12/2026). The bands of heavy
        (rigid) left turners are not included: the span is defined by the
        motorbike and car bands."""
        cache = self._left_bands_cache
        if arm not in cache:
            sim = self.sim
            bands = []
            for road_id, road in sim.roads.items():
                if (road.get("kind") != "connector" or road.get("turn") != "left" or
                        road.get("arm") != arm):
                    continue
                for kind in ("motorbike", "car"):
                    occupied = sim._occupied[kind]
                    width = sim.vehicle_params[kind]["width"]
                    length = sim.vehicle_params[kind]["length"]
                    for lane in range(max(0, sim._lane_count(road_id, kind) - occupied + 1)):
                        shift = (lane + (occupied - 1) / 2.0) * SUBLANE_WIDTH
                        half = width / 2.0
                        if occupied > 1:
                            half += self._sweep(road_id, shift, length, self.sweep_car)
                        else:
                            half += self.sweep_moto
                        bands.append(self._band_id(road_id, shift, shift, half))
            cache[arm] = tuple(bands)
        return cache[arm]

    def _merge_point(self, road):
        """Coordinate s_M on connector ``road`` of the first point from which
        the heading stays within 5 degrees of the end heading, searched
        backwards from the end in 0.05 m steps (MO_HINH_QUAY_DAU.md 2.8)."""
        cache = self.__dict__.setdefault("_merge_cache", {})
        if road not in cache:
            geometry = self.sim._geometry_roads[road]
            cos5 = math.cos(math.radians(5.0))
            n = int(geometry.length / 0.05)
            end = geometry.pose(n * 0.05, 0.0)
            k = n
            while k > 0:
                q = geometry.pose((k - 1) * 0.05, 0.0)
                if q.tx * end.tx + q.ty * end.ty < cos5:
                    break
                k -= 1
            cache[road] = k * 0.05
        return cache[road]

    def _body_half(self, v, base, shift):
        """Half width of the band a body sweeps on path ``base`` at ``shift``:
        half its width plus the swing of its corners on curves."""
        if v.occupied == 1:
            return v.half_width + self.sweep_moto
        if getattr(v, "wheelbase", 0.0) > 0.0:
            return v.half_width + self._rigid_band(v, base, shift)[1]
        return v.half_width + self._sweep(base, shift, v.length, self.sweep_car)

    def _rigid_band(self, v, base, shift):
        """(centre offset, half-width extra) of the band a two-axle rigid
        body sweeps when its front axle follows the path at ``shift``.

        On the tightest curve of the path, radius R of the front axle path,
        the rear axle runs at sqrt(R^2 - wb^2): the body reaches
        R - sqrt(R^2 - wb^2) inside the front axle path, and its outer front
        corner sqrt((R_rear + w/2)^2 + (wb + fo)^2) - (R + w/2) outside it.
        The band is shifted towards the inside of the turn by half the
        difference and widened by half the sum (+0.1 m). Shifts grow to the
        left, so a left (counter-clockwise) turn has its inside at +shift.
        """
        key = (base, int(round(shift / 0.35)), round(v.wheelbase, 2),
               round(v.front_overhang, 2), round(v.half_width, 3))
        cached = self._rigid_band_cache.get(key)
        if cached is not None:
            return cached
        road = self.sim._geometry_roads[base]
        step = 0.5
        n = max(3, int(road.length / step))
        poses = [road.pose(min(road.length, i * step), key[1] * 0.35) for i in range(n + 1)]
        window = 8  # 4 m of reference progress
        curvature, direction = 0.0, 1.0
        for i in range(len(poses) - window):
            a, b = poses[i], poses[i + window]
            cross = a.tx * b.ty - a.ty * b.tx
            turn = abs(math.atan2(cross, a.tx * b.tx + a.ty * b.ty))
            arc = sum(math.hypot(poses[j + 1].x - poses[j].x, poses[j + 1].y - poses[j].y)
                      for j in range(i, i + window))
            if arc > 1e-6 and turn / arc > curvature:
                curvature, direction = turn / arc, (1.0 if cross >= 0 else -1.0)
        wb, fo, hw = v.wheelbase, v.front_overhang, v.half_width
        if curvature < 1e-6:
            result = (0.0, 0.1)
        else:
            radius = max(1.0 / curvature, wb + 0.1)
            rear = math.sqrt(radius * radius - wb * wb)
            inner = radius - rear
            outer = max(0.0, math.hypot(rear + hw, wb + fo) - (radius + hw))
            result = (direction * (inner - outer) / 2.0,
                      min(self.sweep_heavy, (inner + outer) / 2.0 + 0.1))
        self._rigid_band_cache[key] = result
        return result

    def _sweep(self, base, shift, length, cap=None):
        """Corner sweep of a ``length`` m rectangle centred on a path.

        A rectangle kept tangent to a curve of radius R leaves the centre-line
        band by its sagitta (L/2)^2 / (2R) at the outer corners (SUMO adds the
        same term). R is the tightest radius of the path at this lateral
        shift, measured over a 2 m window; 0.1 m covers discretisation. A
        constant 0.75 m used to be added to every car path, straight ones
        included, so through cars held vehicles in the next sublane.
        """
        cap = self.sweep_car if cap is None else cap
        key = (base, int(round(shift / 0.35)), int(round(length * 10)), cap)
        cached = self._sweep_cache.get(key)
        if cached is not None:
            return cached
        road = self.sim._geometry_roads[base]
        step = 0.5
        n = max(3, int(road.length / step))
        poses = [road.pose(min(road.length, i * step), key[1] * 0.35) for i in range(n + 1)]
        window = 4  # 2 m of reference progress
        curvature = 0.0
        for i in range(len(poses) - window):
            a, b = poses[i], poses[i + window]
            turn = abs((math.atan2(b.ty, b.tx) - math.atan2(a.ty, a.tx) + math.pi)
                       % (2 * math.pi) - math.pi)
            # Arc length of THIS sublane (inner sublanes of a turn are shorter).
            arc = sum(math.hypot(poses[j + 1].x - poses[j].x, poses[j + 1].y - poses[j].y)
                      for j in range(i, i + window))
            if arc > 1e-6:
                curvature = max(curvature, turn / arc)
        sweep = min(cap, (length / 2.0) ** 2 * curvature / 2.0 + 0.1)
        self._sweep_cache[key] = sweep
        return sweep

    def _stream(self, movement, arm):
        """Path coordinates between which a left turner on ``movement`` crosses the
        opposing through stream: the sublanes that riders going straight on may use."""
        found = self._stream_cache.get((movement, arm))
        if found is None:
            sim, opposite = self.sim, OPPOSITE[arm]
            approach, base = f"{opposite}_in", sim._connectors_by_turn[opposite, "through"]["id"]
            last = sim._corridor(approach, "motorbike", 1, "through")[1] * SUBLANE_WIDTH
            top = max(0.0, sim._continuous_seam_pose(approach, base, last)[1])
            band = self._band_id(base, 0.0, top, 0.35)
            zones = [z for z in self.zone_map.zones(movement, band) if z.kind == "cross"]
            found = ((min(z.a_in for z in zones), max(z.a_out for z in zones)) if zones
                     else (-INF, -INF))
            self._stream_cache[movement, arm] = found
        return found

    def _band_path(self, v, base, on_conn):
        """Lateral band the vehicle will actually sweep on its connector.

        Lane indices are not enough: crossing the stop-line seam can rebase the
        lateral shift and the vehicle then drifts to its target sublane, so the
        sublane path of its lane index may be metres away from its body.
        """
        sim = self.sim
        # Body half width plus the sweep of a rectangle on a curved path
        # (front/rear corners leave the centre-line band; SUMO adds a sagitta).
        rigid_offset = 0.0
        if v.occupied == 1:
            half = self._body_half(v, base, 0.0)
        else:
            ref = (v.current_lateral_shift if on_conn else
                   sim._continuous_seam_pose(f"{v.arm}_in", base, v.current_lateral_shift)[1])
            if getattr(v, "wheelbase", 0.0) > 0.0 and not on_conn:
                # It will drive the sublane it is mapped to (a heavy vehicle
                # swings out on a right turn).
                lane = sim._mapped_lane(v, v.lane, f"{v.arm}_in", base)
                ref = (lane + (v.occupied - 1) / 2.0) * SUBLANE_WIDTH
            half = self._body_half(v, base, ref)
            if getattr(v, "wheelbase", 0.0) > 0.0:
                rigid_offset = self._rigid_band(v, base, ref)[0]
        if (on_conn and getattr(v, "evading", False) and v.lane_change_progress < 1.0 and
                v.speed >= 0.5):
            # Evasive move checked when it was started: the vehicle reaches
            # every remaining conflict already at its target shift. Not when it had to
            # stop half-way: a U-turning car drove into a rider who stood there, because
            # it saw only the band he was heading for, and both were pinned for 70 s
            # (23/12/2026).
            lo = hi = v.target_lateral_shift
        elif on_conn:
            if getattr(v, "evading", False):
                v.evading = False
            lo = min(v.current_lateral_shift, v.target_lateral_shift)
            hi = max(v.current_lateral_shift, v.target_lateral_shift)
        else:
            shift = sim._continuous_seam_pose(f"{v.arm}_in", base, v.current_lateral_shift)[1]
            lane = sim._mapped_lane(v, v.lane, f"{v.arm}_in", base)
            target = (lane + (v.occupied - 1) / 2.0) * SUBLANE_WIDTH
            n_lanes = sim._lane_count(base, v.kind)
            min_shift = (v.occupied - 1) / 2.0 * SUBLANE_WIDTH
            max_shift = (n_lanes - 1 - (v.occupied - 1) / 2.0) * SUBLANE_WIDTH
            if (min_shift - 0.05 <= shift <= max_shift + 0.05 and
                    not (getattr(v, "wheelbase", 0.0) > 0.0 and abs(shift - target) > 0.3)):
                lo = hi = shift
            else:
                lo, hi = min(shift, target), max(shift, target)
        lo, hi = lo + rigid_offset, hi + rigid_offset
        return self._band_id(base, lo, hi, half)

    @staticmethod
    def _band_id(base, lo, hi, half):
        q = 0.15
        centre = round((lo + hi) / 2.0 / q) * q
        extra = math.ceil(((hi - lo) / 2.0 + abs((lo + hi) / 2.0 - centre)) / 0.1) * 0.1
        return f"{base}#{centre:.2f}:{half + extra:.2f}"

    def _queue_pocket_clear(self, ag, leader, queue, target, lo, hi, duration):
        for g in queue:
            if g is ag:
                continue
            other_lo, other_hi = g.connector_span
            reach = ag.half_width + g.half_width + LATERAL_CLEARANCE
            # Space in the destination band all the way to the
            # leader's shoulder, including a closing rear vehicle.
            if (g.back < leader.front + ag.min_gap and
                    g.front + max(0.0, g.speed - ag.speed) * duration >
                    ag.back - g.min_gap and
                    other_lo - reach < target < other_hi + reach):
                return False
            if (g.back < ag.front + max(0.0, ag.speed - g.speed) * duration and
                    g.front > ag.back - max(0.0, g.speed - ag.speed) * duration and
                    max(lo - other_hi, other_lo - hi) < reach and
                    not self.sim._moving_away(ag.lateral_shift, target,
                                              other_lo, other_hi)):
                return False
        return True

    def _spread_left_queue(self, road, queue, agents, by_vid):
        """Move a slow rider towards an empty place beside its queue leader."""
        width = int(self.negotiator.p.left_row_width)
        if width > 0:
            self._spread_rows(road, queue, agents, by_vid,
                              max(0, self.sim.roads[road]["num_lanes"] - width), True)
            return
        # Front riders choose first. Each accepted sweep is visible to the
        # next rider and to conflict negotiation in this same tick.
        for ag in queue:
            v = by_vid[ag.vid]
            if (v.kind == "heavy" or v.road != road or ag.speed > 3.0 or
                    v.lane_change_progress < 1.0 or
                    v.time_since_lane_change < self.filter_cooldown):
                continue
            leaders = [g for g in queue if g.front > ag.front and
                       g.back - ag.front <= self.negotiator.p.group_gap and
                       not self.negotiator.laterally_apart(ag, g, margin=LATERAL_CLEARANCE)]
            if not leaders:
                continue
            leader = min(leaders, key=lambda g: (g.back, g.vid))
            if (leader.speed >= 1.0 or leader.road != road or
                    leader.front + v.gap >= self.sim.roads[road]["length"]):
                continue
            for dl in (1, -1, 2, -2):
                lane = v.lane + dl
                if not 0 <= lane <= self.sim._lane_count(road, v.kind) - v.occupied:
                    continue
                target = (lane + (v.occupied - 1) / 2.0) * SUBLANE_WIDTH
                lo, hi = sorted((v.current_lateral_shift, target))
                duration = v.lane_change_duration(hi - lo)
                if not self._queue_pocket_clear(ag, leader, queue, target, lo, hi, duration):
                    continue
                swept = self._band_id(road, lo, hi, self._body_half(v, road, ag.lateral_shift))
                # Never start a move into cross traffic already at the
                # rider's body or reaching it during the lateral move.
                if self._cross_traffic_during(ag, road, swept, duration, agents):
                    continue
                self._start_filter(v, lane)
                ag.movement = swept
                ag.connector_span = (lo, hi)
                break

    def _cross_traffic_during(self, ag, road, swept, duration, agents):
        braking_room = ag.speed ** 2 / (2.0 * ag.decel) + ag.min_gap
        return any(z.a_in <= ag.front + braking_room and ag.back < z.a_out and
                   g.back < z.b_out and self.negotiator.arrival(g, z.b_in) <= duration
                   for g in agents if g.corridor != road and (g.on_junction or not g.passive)
                   for z in self.zone_map.zones(swept, g.movement))

    def _through_row_band(self, road, arm):
        """Sublanes of ``road`` that held through riders may spread over.

        The sublanes the through corridor of the approach leads to
        (median-aligned, as ``_mapped_lane``): riders do not spread into the
        paths of the turns of their own arm. With ``through_rows_wide``
        (30/11/2026) out to the kerb edge of the connector: the free road
        still ends before the path of any vehicle that has yet to pass, own-
        arm right turns included (_spread_rows). Never towards the median:
        the opposing left turners wait and cross there, and riders spread
        into it locked the box for 25 s.
        """
        sim = self.sim
        in_lanes = sim._lane_count(f"{arm}_in", "motorbike")
        first, final = (sim._corridor(f"{arm}_in", "motorbike", 1, "through")
                        if hasattr(sim, "_corridor") else sim._through_corridor(in_lanes))

        def mapped(lane):
            # Sublane of the connector the corridor sublane leads to (the
            # continuous seam mapping, as ``_mapped_lane`` in safe mode).
            shift = sim._continuous_seam_pose(f"{arm}_in", road, lane * SUBLANE_WIDTH)[1]
            return int(round(shift / SUBLANE_WIDTH))

        low = 0 if self.negotiator.p.through_rows_wide else max(0, mapped(first))
        return low, mapped(final)

    def _spread_rows(self, road, queue, agents, by_vid, low, cars, high=None, four_only=False):
        """Riders waiting in the junction fill rows (lach dan hang).

        A slow rider held close behind a slow body of its queue looks up to
        three sublanes either side, between sublanes ``low`` and ``high``
        (left turns: the ``left_row_width`` sublanes next to the inner edge
        of the connector; through: the sublanes the through corridor of the
        approach leads to), for more free road ahead (up to the front of the
        row) and slips sideways into the best place. Cars take part only with
        ``cars``; heavy vehicles never.
        The lateral move passes only behind bodies, not through one that is
        alongside; it never starts into cross traffic, and the free road
        counts only up to the first conflict zone that a visible vehicle of
        another movement still has to pass (riders do not stop in its path).
        Riders who find no place wait in a second row and move up when a
        place opens.
        """
        p = self.negotiator.p
        row_front = max((g.front for g in queue if g.speed < 1.0 and g.road == road),
                        default=None)
        if row_front is None or row_front + 0.5 >= self.sim.roads[road]["length"]:
            return
        # Vehicles of other movements that may still cross this connector.
        foes = [g for g in agents if g.corridor != road and (g.on_junction or not g.passive)]
        corridor_agents = [g for g in agents if g.corridor == road]
        for ag in queue:
            v = by_vid[ag.vid]
            gap_engine = self.sim.four_wheel_gap
            four = four_only and gap_engine.junction and gap_engine.enabled.get(v.kind, False)
            if four_only and not four:
                continue
            profile = gap_engine.profiles[v.kind] if four else None
            if ((v.kind == "heavy" and not four) or (not cars and v.occupied > 1 and not four) or
                    v.road != road or ag.speed > 3.0 or
                    v.lane_change_progress < 1.0 or
                    v.time_since_lane_change < self.filter_cooldown or
                    ag.front >= row_front - 0.5):
                continue
            cap = row_front - ag.front

            def room(shift, half):
                # Free road ahead of ag at lateral position ``shift``, up to
                # the front of the row; -1 when a body is alongside it.
                best = cap
                for g in queue:
                    if g is ag:
                        continue
                    lo_g, hi_g = g.connector_span
                    if max(lo_g - shift, shift - hi_g, 0.0) >= half + g.half_width + LATERAL_CLEARANCE:
                        continue
                    if g.front <= ag.back:
                        continue  # behind
                    if g.back < ag.front:
                        return -1.0  # alongside
                    best = min(best, g.back - ag.front - ag.min_gap)
                return best

            own = room(v.current_lateral_shift, ag.half_width)
            held_gap = profile.leader_gap if four else p.group_gap
            if own > held_gap:
                continue  # not held: it simply rolls on
            ahead = [g for g in queue if g is not ag and g.front > ag.front and
                     g.back - ag.front <= held_gap + ag.min_gap and
                     not self.negotiator.laterally_apart(ag, g, margin=LATERAL_CLEARANCE)]
            if not ahead or min(ahead, key=lambda g: g.back).speed >= 1.0:
                continue
            best = None
            n_lanes = self.sim._lane_count(road, v.kind)
            kind_low = low
            if high is None:
                # Left-row width counts from the inner edge of the lanes
                # usable by this class, not across a banned strip.
                public = self.sim.roads[road]["num_lanes"]
                kind_low = low + n_lanes - public
            top = n_lanes - v.occupied if high is None else min(high, n_lanes - v.occupied)
            if four and high is not None:
                top = min(top, high - v.occupied + 1)
            for dl in (1, -1, 2, -2, 3, -3):
                lane = v.lane + dl
                if not kind_low <= lane <= top:
                    continue
                target = (lane + (v.occupied - 1) / 2.0) * SUBLANE_WIDTH
                free = room(target, ag.half_width)
                if free - max(0.0, own) < 1.5:
                    continue
                # Do not stand in the path of a visible vehicle of another
                # movement: stop before the first conflict zone it still has
                # to pass (or give up if that zone is already at the body).
                band = self._band_id(road, target, target, self._body_half(v, road, target))
                for g in foes:
                    for z in self.zone_map.zones(band, g.movement):
                        if g.back < z.b_out and z.a_out > ag.back - ag.min_gap:
                            free = min(free, z.a_in - ag.min_gap - ag.front)
                gain = free - max(0.0, own) - 0.3 * (abs(dl) - 1)
                if gain < (profile.row_gain if four else 1.5) or (best is not None and gain <= best[0]):
                    continue
                lo, hi = sorted((v.current_lateral_shift, target))
                path = None
                if four:
                    path = gap_engine.candidate(self.sim, v, lane, None, free)
                    if path is None:
                        continue
                duration = (path.distance / max(0.5, v.speed) if path is not None
                            else v.lane_change_duration(hi - lo))
                # The sideways path: no body of the queue alongside the rider
                # (or closing on it) inside the swept band. Every vehicle of
                # the corridor counts, also one still on the approach or of
                # another type: a rider at 1 m/s moved over just ahead of one
                # crossing the line at 6.8 m/s, which then stopped in one
                # tick (01/12/2026 audit).
                blocked = False
                for g in corridor_agents:
                    if g is ag:
                        continue
                    other_lo, other_hi = g.connector_span or (g.connector_shift, g.connector_shift)
                    if (g.back < ag.front + max(0.0, ag.speed - g.speed) * duration and
                            g.front > ag.back - max(0.0, g.speed - ag.speed) * duration and
                            max(lo - other_hi, other_lo - hi) < ag.half_width + g.half_width + LATERAL_CLEARANCE and
                            not self.sim._moving_away(ag.lateral_shift, target,
                                                      other_lo, other_hi)):
                        blocked = True
                        break
                if blocked:
                    continue
                swept = self._band_id(road, lo, hi, self._body_half(v, road, ag.lateral_shift))
                if self._cross_traffic_during(ag, road, swept, duration, agents):
                    continue
                best = (gain, lane, swept, lo, hi, path)
            if best is not None:
                _, lane, swept, lo, hi, path = best
                self._start_filter(v, lane)
                if path is not None:
                    v.gap_path = path
                    v.lateral_duration = path.distance / max(0.5, v.speed)
                    gap_engine.counts[(v.kind, "junction_started")] += 1
                self.row_moves += 1
                ag.movement = swept
                ag.connector_span = (lo, hi)
        if cars and not four_only and self.sim.four_wheel_gap.junction:
            self._spread_rows(road, queue, agents, by_vid, low, cars, high, four_only=True)

    def step(self, dt):
        sim = self.sim
        now = sim.cycle * dt
        # Seconds per tick, read by ``NegotiationParams.blocked_holder_free``.
        self.negotiator.tick_length = dt
        agents, by_vid = [], {}
        # Clearing a stale entry token mirrors the reservation mode.
        for v in sim.vehicles:
            if (v.junction_entry_token and v.road == f"{v.arm}_in"
                    and v.position <= sim._stop_position(v) + 1e-8
                    and not (sim._green_for(v) if hasattr(sim, "_green_for") else sim._arm_is_green(v.arm))):
                v.junction_entry_token = False
        live = set()
        claim_switch = self.negotiator.p.uturn_creep_claim
        green_left = INF
        if claim_switch:
            # Seconds of green left, yellow not counted (D1, 05/12/2026).
            left = sim._green_remaining()
            green_left = INF if left is None else left
        for v in sim.vehicles:
            road, _ = sim._road_state(v)
            base = v.conn_road
            on_conn = road == base
            on_in = road == f"{v.arm}_in"
            if not (on_conn or on_in):
                continue
            vid = v.creation_id
            live.add(vid)
            w = self.wait.get(vid, 0.0)
            self.wait[vid] = w + dt if v.speed < 1.0 else max(0.0, w - 2 * dt)
            # Time held by a conflict. It keeps running while the vehicle
            # stays (almost) still: a wait that drops out of the decisions
            # for a tick (a squeeze release that a body in the way made
            # useless) must not restart the clock, or the patience rules
            # that depend on it (reclaim, squeeze) never fire again.
            previous = self.hold.get(vid, 0.0)
            held = v.speed < 1.0 and (vid in self._conflict_held or previous > 0.0)
            self.hold[vid] = previous + dt if held else 0.0
            green = (sim._green_for(v) if hasattr(sim, "_green_for") else sim._arm_is_green(v.arm))
            if not green and self._still_opposed(sim, v):
                green = True
            if on_in:
                stop_pos = sim._stop_position(v)
                committed = v.position > stop_pos + 1e-8 or v.junction_entry_token
                horizon = (max(30.0, v.speed * v.speed / (2.0 * max(1.0, v.decel)) + v.speed * 0.8 + 6.0)
                           if v.speed > 3.0 else max(10.0, v.speed * 2.0 + 4.0))
                passive = not committed and not green
                if passive and stop_pos - v.position > 8.0:
                    continue
                if not committed and green and stop_pos - v.position > horizon:
                    continue
            else:
                passive = False
            movement = self._band_path(v, base, on_conn)
            # Connector progress of the front. Crossing the stop line rebases
            # progress through the seam pose, so an approach vehicle's
            # distance past the line is shifted by its seam offset.
            seam_pose = (None if on_conn else sim._continuous_seam_pose(
                f"{v.arm}_in", base, v.current_lateral_shift))
            seam_off = 0.0 if on_conn else seam_pose[0]
            seam_shift = v.current_lateral_shift if on_conn else seam_pose[1]
            pose = sim._geometry_roads[road].pose(
                sim._road_state(v)[1], v.current_lateral_shift)
            self._seam_off[vid] = seam_off
            front = v.position + v.length / 2.0 - v.approach_end + seam_off
            box = getattr(sim, "_box_speed", None)
            desired = min(v.desired, box(v.arm) if box is not None
                          else getattr(sim, "junction_speed", 40.0 / 3.6))
            if v.maneuver == "uturn" and sim.curve_lat_accel > 0:
                # The arrival / clearing times of a U-turn (``arrival``,
                # ``leave``, hence the logit total gap) use the speed its
                # tight curve allows, sqrt(a_lat * R) (29/11/2026). Left turns
                # keep the 40 km/h bound they were calibrated with.
                # The lateral acceleration is that of the class (22/12/2026).
                own = min(v.lat_accel, sim.curve_lat_accel) if v.lat_accel > 0 else None
                desired = min(desired, min(sim._curve_profile(base, seam_shift, own)[0]))
            if getattr(sim, "driver_box_speed", False):
                desired = min(v.desired, desired * sim._driver_factor(v))
            profile = None
            if v.maneuver == "uturn":
                profile = sim._curve_profile(base, seam_shift)
            ag = Agent(vid=str(vid), movement=movement, arm=v.arm, turn=v.maneuver,
                       front=front, length=v.length, speed=max(0.0, v.speed),
                       accel=v.accel, decel=v.decel,
                       max_decel=min(7.5, 2.0 * v.decel), min_gap=max(0.5, v.gap),
                       desired=desired, motorbike=v.occupied == 1,
                       on_junction=on_conn or v.position + v.length / 2.0 > v.approach_end,
                       arm_green=green,
                       green_age=self._green_age(sim, v, green),
                       lateral_shift=v.current_lateral_shift,
                       half_width=sim._half_width(v),
                       connector_shift=(v.current_lateral_shift if on_conn else
                                        seam_shift),
                       connector_span=((min(v.current_lateral_shift, v.target_lateral_shift),
                                        max(v.current_lateral_shift, v.target_lateral_shift))
                                       if on_conn else (seam_shift, seam_shift)),
                       xy=(pose.x, pose.y), heading=(pose.tx, pose.ty),
                       units=(sim._body_axis_points(v)
                              if getattr(v, "wheelbase", 0.0) > 0.0 else None),
                       wait_time=self.wait[vid], road=road, hold_time=self.hold[vid],
                       commit_time=self.commit.get(vid), passive=passive,
                       stalled=(v.speed < 0.5 and v.leading_distance < max(0.5, v.gap) + 1.5))
            if v.maneuver == "left":
                ag.stream_in, ag.stream_out = self._stream(movement, v.arm)
            if claim_switch and v.maneuver == "uturn":
                # Plain green only (not yellow, not all-red): the creeping
                # U-turner claims the lane on green, not on a yellow "go".
                if hasattr(sim, "_movement_is_green"):
                    ag.clean_green = bool(sim._movement_is_green(v.arm, v.maneuver))
                    left_v = sim._green_remaining_for(v.arm, v.maneuver)
                    ag.green_left = INF if left_v is None else left_v
                else:
                    ag.clean_green = bool(sim._arm_is_green(v.arm) and not sim.yellow_phase)
                    ag.green_left = green_left
            if profile is not None:
                if (not ag.motorbike and v.uturn_exit > v.uturn_k and
                        not self.negotiator.p.uturn_creep):
                    # The wait line of 02/12/2026 is replaced by the creeping
                    # rule (``uturn_creep``, 04/12/2026): neither set nor used.
                    ag.uturn_wait_line = 0.0
                # Merge point and path scale of a U-turner (MO_HINH 2.8, 7.2).
                ag.merge_s = self._merge_point(base)
                ag.path_scale = profile[1]
                ag.scale_step = sim.CURVE_STEP
            agents.append(ag)
            by_vid[ag.vid] = v
        for vid in tuple(self.wait):
            if vid not in live:
                del self.wait[vid]
                self.hold.pop(vid, None)
                self.commit.pop(vid, None)
        # Group size: same-approach, same-movement vehicles bunched just behind.
        groups = {}
        for ag in agents:
            if ag.turn == "through":
                continue
            groups.setdefault((ag.arm, ag.corridor), []).append(ag)
        if self.filter_enabled and self.negotiator.p.through_rows:
            # Through riders held inside the junction do not wait in single
            # file either: they spread over the free width of their connector.
            through = {}
            for ag in agents:
                if ag.turn == "through" and ag.motorbike and ag.road == ag.corridor:
                    through.setdefault(ag.corridor, []).append(ag)
            for road, members in through.items():
                if len(members) > 1:
                    members.sort(key=lambda g: -g.front)
                    low, high = self._through_row_band(road, members[0].arm)
                    self._spread_rows(road, members, agents, by_vid, low, False, high)
        if self.filter_enabled and self.negotiator.p.through_rows and sim.four_wheel_gap.junction:
            # Evaluate the add-on after the unchanged motorcycle row policy.
            # If every optional path is rejected, legacy decisions are intact.
            through_four = {}
            for ag in agents:
                if ag.turn == "through" and ag.road == ag.corridor:
                    through_four.setdefault(ag.corridor, []).append(ag)
            for road, members in through_four.items():
                if len(members) > 1:
                    members.sort(key=lambda g: -g.front)
                    low, high = self._through_row_band(road, members[0].arm)
                    self._spread_rows(road, members, agents, by_vid, low, False,
                                      high, four_only=True)
        for (_, road), members in groups.items():
            members.sort(key=lambda g: -g.front)
            if self.filter_enabled and len(members) > 1 and members[0].turn == "left":
                self._spread_left_queue(road, members, agents, by_vid)
            slow_prefix = [0]
            for ag in members:
                slow_prefix.append(slow_prefix[-1] + (ag.speed < 4.0))
            end = 1
            for i, ag in enumerate(members):
                end = max(end, i + 1)
                while end < len(members) and ag.front - members[end].front <= self.group_window:
                    end += 1
                ag.group_size = 1 + slow_prefix[end] - slow_prefix[i + 1]
            # Vu & Shimizu (2010) group: a vehicle joins when it is within
            # l0 of the nearest member (bumper gap) and moves the same way
            # (same connector). MC1 counts the motorcycles of the group.
            chain, chains = [], []
            min_back = math.inf
            for ag in members:
                if chain and min_back - ag.front > self.negotiator.p.group_gap:
                    chains.append(chain)
                    chain = []
                    min_back = math.inf
                chain.append(ag)
                min_back = min(min_back, ag.back)
            if chain:
                chains.append(chain)
            for chain in chains:
                motos = sum(1 for other in chain if other.motorbike)
                for ag in chain:
                    ag.group_moto = max(1, motos)
        for ag in agents:
            vid = int(ag.vid)
            if ag.on_junction and not ag.arm_green and vid not in self.commit:
                self.commit[vid] = now  # clearing after the phase ended
                ag.commit_time = now
        bg_waits = getattr(sim, "_body_guard_waits", {})
        bg_blockers = getattr(sim, "_body_guard_blockers", {})
        leaders = getattr(sim, "_leader_by_vid", {})
        extra_waits = [
            (str(vid), str(blk))
            for vid, blk in bg_blockers.items()
            if bg_waits.get(vid, 0) >= 3 and vid in live and blk in live
        ]
        contacts = tuple(extra_waits)
        for ag in agents:
            if ag.stalled:
                lid = leaders.get(int(ag.vid), -1)
                if lid in live and lid != int(ag.vid):
                    extra_waits.append((ag.vid, str(lid)))
        stop, commits = self.negotiator.decide(agents, now, tuple(extra_waits), contacts)
        if claim_switch:
            # Creeping U-turners (05/12/2026, ``uturn_creep_claim``): their
            # speed cap for this tick, by creation id (read by ``_idm``).
            caps = self.negotiator.creep_caps
            sim._creep_caps = ({by_vid[vid].creation_id: cap for vid, cap in caps.items()
                                if vid in by_vid} if caps else {})
        # A seam follower is longitudinal traffic, not a crossing foe. The
        # negotiator's fixed seam stop can appear only after its leader enters
        # the connector, forcing an impossible one-tick stop. Follow the
        # leader's moving rear bumper instead, including its next-tick speed.
        seam_followers = {d.second for d in self.negotiator.last_decisions
                          if d.reason in ("seam_follow", "diverge")}
        seam_targets = {}
        for decision in self.negotiator.last_decisions:
            if decision.reason != "seam_follow":
                continue
            leader = by_vid.get(decision.first)
            follower = by_vid.get(decision.second)
            if (leader is None or follower is None or
                    leader.arm != follower.arm or leader.to_arm != follower.to_arm or
                    leader.position <= follower.position):
                continue
            if ((leader.wheelbase > 0.0 or follower.wheelbase > 0.0) and
                    leader.position <= follower.position + follower.length / 2.0):
                # Beside a long body, not ahead of it: with a 9 m truck the
                # centres say little about order. When the other centre is
                # still alongside the truck, the truck's band envelope
                # touches the other body's band, the bodies do not (lateral
                # checks keep them apart). Taking its rear as the stop put
                # the stop metres behind the truck's own nose.
                continue
            stopping_front = (leader.position - leader.length / 2.0 -
                              follower.gap)
            target = (stopping_front - follower.approach_end +
                      self._seam_off.get(follower.creation_id, 0.0))
            # Several vehicles can lead across the seam: the nearest governs.
            # (Each used to overwrite the previous one, so the last in the
            # list decided, whichever it was.)
            if decision.second not in seam_targets or target < seam_targets[decision.second][0]:
                seam_targets[decision.second] = (target, leader.speed)
        for vid, (target, speed) in seam_targets.items():
            # Replace the negotiator's static seam stop by the moving bumper,
            # unless a crossing conflict holds the vehicle clearly earlier
            # (the seam stop itself lies within min_gap - gap of ``target``).
            if stop[vid][0] >= target - 0.6:
                stop[vid] = (target, speed)
        for vid in commits:
            self.commit.setdefault(int(vid), now)
        sim._junction_stop = {}
        for vid in tuple(self._seam_off):
            if vid not in live:
                del self._seam_off[vid]
        grants = set()
        # Keep the box clear for clearing traffic (SUMO: a vehicle may not
        # enter while a foe that is already on the junction is in its way).
        # A vehicle whose arm has green waits at the stop line as long as a
        # vehicle left over from the previous phase still has to cross its path.
        # Only vehicles that will actually cross count: one on its connector,
        # or one past the line that holds an entry token. A red-arm vehicle
        # standing with its nose over the line is not clearing anything and
        # must not keep every conflicting approach closed.
        # The hold follows the negotiator's own verdict: a vehicle waits at
        # the line only when it would otherwise have to stop inside the box
        # for that leftover. A leftover that leaves the shared zone before
        # the vehicle can reach it holds nobody (it used to: any shared zone
        # not yet cleared by both was enough, however far apart in time).
        blocked_by_clearing = set()
        if self.box_clear:
            holds = self.negotiator.clearing_holds
            # Green vehicles already waiting inside the box for a leftover.
            # A vehicle that is still rolling towards a distant wait point is
            # not waiting yet and closes nothing behind it.
            waiting_inside = [ag for ag in agents
                              if ag.on_junction and ag.arm_green and ag.vid in holds
                              and (ag.speed < 1.0 or
                                   stop[ag.vid][0] - ag.front < self.advance_min + ag.length)]
            for ag in agents:
                if ag.on_junction or ag.passive or not ag.arm_green:
                    continue
                # Nobody queues behind a vehicle that waits in the box: the
                # queue would stand across the paths of other leftovers.
                # Only the lateral band of that vehicle is closed; the other
                # sublanes of the stream stay open.
                if any(w.corridor == ag.corridor and
                       not self.negotiator.laterally_apart(ag, w)
                       for w in waiting_inside):
                    blocked_by_clearing.add(ag.vid)
                    continue
                if ag.vid in holds:
                    # It has to yield to a leftover: it does so at the line.
                    # Moving up to a wait point inside the junction was tried
                    # and locked the box (random policy, seed 1): the waiting
                    # bodies end up in the paths of other leftovers.
                    blocked_by_clearing.add(ag.vid)
        storage = {}
        for ag in agents:
            v = by_vid[ag.vid]
            if ((ag.on_junction or v.junction_entry_token) and ag.turn in ("left", "uturn")
                    and ag.commit_time is None):
                # Motorbike equivalents: a car counts 2, a 9 m heavy vehicle 4.
                storage[ag.arm] = storage.get(ag.arm, 0) + (
                    1 if ag.motorbike else max(2, int(round(ag.length / 2.25))))
        for ag in agents:
            v = by_vid[ag.vid]
            s, obstacle_speed = stop[ag.vid]
            if math.isfinite(s):
                sim._junction_stop[v.creation_id] = (
                    v.approach_end + s - self._seam_off.get(v.creation_id, 0.0), obstacle_speed)
            if ag.on_junction or v.road != f"{v.arm}_in":
                continue
            committed = (v.position > sim._stop_position(v) + 1e-8) or v.junction_entry_token
            # An earlier grant cannot be revoked only metres from the stop
            # line after the vehicle has passed its braking point. The
            # connector provides storage while it yields at the exit merge.
            dilemma_hold = (v.creation_id in sim._junction_grants and
                            v.speed >= 4.0 and
                            sim._stop_position(v) - v.position <=
                            v.speed ** 2 / (2.0 * max(1.0, v.decel)))
            room_ok = ((committed and v.maneuver != "right") or
                       dilemma_hold or sim._destination_has_room(v))
            # Enter only if the whole body fits before the wait point, and
            # (for left turns) while waiting storage inside the junction is left.
            needs_storage = ag.turn in ("left", "uturn") and math.isfinite(s) and not committed
            units = 1 if ag.motorbike else max(2, int(round(ag.length / 2.25)))
            store_ok = (not needs_storage or
                        storage.get(ag.arm, 0) + units <= self.negotiator.p.wait_storage)
            # Creeping: a vehicle may cross the stop line whenever it can
            # move forward at all; it then inches up to its stop point
            # inside the junction instead of waiting behind the line.
            # A stop target that is only the moving rear bumper of the
            # vehicle ahead on the same path is ordinary car following. It
            # must not deny entry: that halted every follower at the line for
            # a tick or two while its leader pulled away (stop-and-go
            # discharge and one-tick stops from crawl speed).
            following = obstacle_speed > 0.5 and ag.vid in seam_followers
            # A truck or bus granted entry a moment ago cannot always stop
            # on the line when the grant is withdrawn (a foe enters the zone
            # it will cross later): its hard braking is about 4.2 m/s^2
            # (passengers standing, load), so stopping metres before the
            # line from 3.6 m/s is not possible. It keeps its entry and
            # brakes to the negotiator's stop point before the conflict
            # zone instead, which it can reach (SUMO MSLink: an approaching
            # vehicle that cannot brake in time keeps its link).
            # Cars and motorbikes alike (30/11/2026 audit): a grant withdrawn
            # 0.1-0.5 m before the line at 2-4 m/s, because the exit filled
            # up or a vehicle ahead started to wait in the box, stopped the
            # follower on the line in one tick (> 8 m/s^2). Without a stop
            # point on its path it simply goes on behind its leader.
            brake_through = False
            if (v.creation_id in sim._junction_grants and
                    v.speed > 0.5 and not ag.passive):
                hard = max(4.2, 1.4 * v.decel)
                to_line = sim._stop_position(v) - v.position
                front = v.position + v.length / 2.0 - v.approach_end
                brake_through = (
                    v.speed * v.speed > 2.0 * hard * max(0.0, to_line) and
                    (not math.isfinite(s) or
                     s - front >= v.speed * v.speed / (2.0 * hard)))
            if brake_through or ((s > self.creep_min or not math.isfinite(s) or following)
                    and room_ok and store_ok
                    and not ag.passive and ag.vid not in blocked_by_clearing):
                grants.add(v.creation_id)
                v.junction_wait_since = None
                if v.position + max(0.0, v.speed) * dt >= sim._stop_position(v):
                    v.junction_entry_token = True
                    if needs_storage:
                        storage[ag.arm] = storage.get(ag.arm, 0) + units
            elif v.junction_wait_since is None:
                v.junction_wait_since = now
        sim._junction_grants = grants
        self._last_blocked_by_clearing = blocked_by_clearing
        self._conflict_held = {int(d.second) for d in self.negotiator.last_decisions
                               if d.reason not in ("seam_follow", "diverge")}
        if self.filter_enabled:
            self._filter(agents, by_vid, stop, dt)
        if self.negotiator.p.evade:
            self._evade(agents, by_vid, stop, now)
        if self.negotiator.p.overtake or self.negotiator.p.overtake_left:
            self._overtake(agents, by_vid, stop)
        if claim_switch and self.negotiator.p.uturn_left_shift:
            self._left_shift(agents, by_vid, now)
        if self.negotiator.retarget_requests:
            self._retarget(by_vid)
        return stop

    def _retarget(self, by_vid):
        """Apply the retarget requests of this tick (04/12/2026, MO_HINH 4.5).

        The rule lives here, not in the simulator: the negotiator knows the
        hold point (``can_hold``) and the adapter keeps the hold clock. The
        simulator only knows the ladder of options (``_retarget_uturn``) and
        updates the route of the vehicle. The hold clock restarts, so the next
        retarget (and the forcing of ``uturn_force_after``) counts from now.
        The negotiator recomputes zones and the corridor span of the new band
        next tick from ``conn_road`` (``_band_path``)."""
        stats = self.negotiator.stats
        for vid in sorted(self.negotiator.retarget_requests, key=int):
            v = by_vid.get(vid)
            if v is None:
                continue
            option = self.sim._retarget_uturn(v)
            if option is None:
                continue
            self.hold[v.creation_id] = 0.0
            stats["uturn_retarget"] = stats.get("uturn_retarget", 0) + 1
            key = f"uturn_retarget_to_{option['road']}"
            stats[key] = stats.get(key, 0) + 1

    # ------------------------------------------------------------ filtering
    def _filter(self, agents, by_vid, stop, dt):
        """Lach: a motorbike held inside the junction by a crossing foe shifts
        up to ``FILTER_REACH`` sideways when that lateral band is free and does
        not run into the foe that holds it (cf. SUMO SL2015 sublane changes,
        lateral gap selection of Lee, Polak & Bell 2009).

        Left turners and, since 29/11/2026, U-turners. A U-turning motorbike
        starts on the innermost sublane of its concentric connector, so it can
        only move outwards, to a larger radius."""
        sim = self.sim
        blockers = {}
        for d in self.negotiator.last_decisions:
            if d.reason not in ("seam_follow", "diverge"):
                blockers.setdefault(d.second, []).append(d.first)
        ag_by_vid = {ag.vid: ag for ag in agents}
        for ag in agents:
            # A permissive right turn merges with a through stream. A lateral
            # filtering move changes its conflict band after the through
            # vehicle has committed, so keep it in its curb corridor here.
            # Moving through motorbikes are handled by _evade; stalled ones
            # below 0.5 m/s may filter past the crossing body that blocks them.
            if (not ag.motorbike or ag.turn not in ("left", "uturn", "through") or
                    not ag.on_junction or ag.vid not in blockers):
                continue
            v = by_vid[ag.vid]
            quick = getattr(sim, "quick_lateral", False)
            if ag.turn == "through":
                if quick:
                    # Decide while still rolling slowly towards the stop,
                    # as soon as the hold is known (29/11/2026); standing
                    # riders no longer wait 0.6 s first.
                    if v.speed >= 1.5 or (v.speed < 0.5 and ag.hold_time < 0.2):
                        continue
                elif v.speed >= 0.5 or ag.hold_time < 0.6:
                    continue
            road = v.conn_road
            if v.road != road or v.lane_change_progress < 1.0:
                continue
            if v.time_since_lane_change < (0.6 if quick else self.filter_cooldown):
                continue
            if ag.turn != "through" and v.speed < self.filter_min_speed:
                # A sideways move advances only with forward motion
                # (``LATERAL_TAN_MOTO``, 29/11/2026): one started at a
                # standstill would leave the bike straddling two bands.
                # Stalled through bikes (above) are the exception: they lach
                # past the crossing body that holds them, and the move goes
                # on once they creep forward (or after LATERAL_FALLBACK_AFTER).
                continue
            s_stop, _ = stop[ag.vid]
            if not math.isfinite(s_stop) or s_stop - ag.front > 6.0:
                continue  # not (yet) held close to a conflict
            foes = [ag_by_vid[f] for f in blockers[ag.vid] if f in ag_by_vid]
            if not foes:
                continue
            n_lanes = sim._lane_count(road, v.kind)
            prog = v.position - v.approach_end
            best = None
            for dl in FILTER_OFFSETS:
                lane = v.lane + dl
                if not 0 <= lane <= n_lanes - v.occupied:
                    continue
                target = (lane + (v.occupied - 1) / 2.0) * SUBLANE_WIDTH
                lo, hi = min(v.current_lateral_shift, target), max(v.current_lateral_shift, target)
                # physical room on the connector beside / ahead of the bike
                room = True
                for o in sim.vehicles:
                    if o is v or o.road != road:
                        continue
                    op = o.position - o.approach_end
                    if abs(op - prog) - (o.length + v.length) / 2 >= 1.0:
                        continue
                    olo = min(o.current_lateral_shift, o.target_lateral_shift)
                    ohi = max(o.current_lateral_shift, o.target_lateral_shift)
                    if max(lo - ohi, olo - hi, 0.0) < v.half_width + o.half_width + LATERAL_CLEARANCE:
                        room = False
                        break
                if not room:
                    continue
                cand = self._target_band(v, road, target)
                # the new band must get past every foe that holds the bike now
                clear = True
                for f in foes:
                    for z in self.zone_map.zones(cand, f.movement):
                        if z.a_out > ag.back and f.back < z.b_out:
                            clear = False
                            break
                    if not clear:
                        break
                if clear:
                    # nothing else may cross the new band right where the
                    # bike is or within a few metres ahead of it
                    for g in agents:
                        if g is ag or g.corridor == ag.corridor or g.passive:
                            continue
                        for z in self.zone_map.zones(cand, g.movement):
                            if (g.back < z.b_out and z.a_out > ag.back - 0.5 and
                                    z.a_in < ag.front + 4.0):
                                clear = False
                                break
                        if not clear:
                            break
                if clear:
                    best = lane
                    break
            if best is None:
                continue
            self._start_filter(v, best)

    def _start_filter(self, v, lane):
        v.lane_change_from = v.lane
        v.lane = lane
        v.start_lateral_shift = v.current_lateral_shift
        v.target_lateral_shift = (lane + (v.occupied - 1) / 2.0) * SUBLANE_WIDTH
        v.lane_change_progress = 0.0
        v.time_since_lane_change = 0.0
        dist = abs(v.target_lateral_shift - v.start_lateral_shift)
        v.lateral_duration = v.lane_change_duration(dist)
        self.filter_moves += 1
        if v.maneuver == "uturn":
            self.filter_moves_uturn += 1
        elif v.maneuver == "through":
            self.filter_moves_through += 1

    # ------------------------------------------------------------ evasion
    def _target_band(self, v, road, target):
        half = self._body_half(v, road, target)
        return self._band_id(road, target, target, half)

    def _evade_clear(self, alt, ego, main, agents, d_move, swept, force=False):
        """Can ``alt`` (ego in its target band) go on without stopping?

        Returns (ok, kind) with kind "cut_tail" / "run_in_front" relative to
        the left turner ``main`` that holds ego now, or "swerve" when the new
        band no longer meets its path at all. With ``force`` the left turner
        ``main`` may be made to give way (kind "run_in_front_forced") if it
        has not committed and can still brake comfortably. When not ok, kind
        describes the blocking conflict (for diagnostics). ``main`` None: no
        vehicle holds ego (``_overtake``), kind "free".
        """
        neg = self.negotiator
        # The same margins the negotiation itself grants: a time gap to pass
        # ahead of a vehicle, the follow gap to pass behind it.
        ahead_gap = max(self.negotiator.p.evade_pet, neg.timegap(ego))
        behind_gap = neg.follow_gap(ego)
        kind = None
        for g in agents:
            if g is ego or g.corridor == ego.corridor or (g.passive and not g.on_junction):
                continue
            checks = [(alt, z) for z in self.zone_map.zones(alt.movement, g.movement)
                      if alt.back < z.a_out and g.back < z.b_out]
            # conflicts reached while the body is still moving sideways
            checks += [(swept, z) for z in self.zone_map.zones(swept.movement, g.movement)
                       if swept.back < z.a_out and g.back < z.b_out and
                       z.a_in < ego.front + d_move]
            # A crossing minor that has not committed, has not accepted a gap
            # in front of ego and can still brake will yield to ego as it
            # yields to any major (only the left turner that holds ego now
            # is passed by timing alone).
            yields = (g is not main and neg.is_minor(g) and g.commit_time is None and
                      (g.vid, ego.vid) not in neg._accepted)
            forceable = (force and g is main and g.commit_time is None and
                         not g.passive)
            for who, z in checks:
                if neg.in_zone(g, z.b_in, z.b_out) and g.speed < 0.5:
                    return False, ("stalled", g is main, g.turn, who is swept)
                if (yields and not neg.in_zone(g, z.b_in, z.b_out) and
                        neg.can_stop(g, z.b_in, 0.6 * g.max_decel)):
                    continue
                e_in = neg.arrival(who, z.a_in)
                e_out = neg.gone(who, z.a_in, z.a_out, z.kind, g.min_gap)
                g_in = neg.arrival(g, z.b_in)
                g_out = neg.gone(g, z.b_in, z.b_out, z.kind, who.min_gap)
                if neg.in_zone(g, z.b_in, z.b_out):
                    g_in = 0.0
                if e_out + ahead_gap <= g_in:
                    side = "run_in_front"
                elif e_in >= g_out + behind_gap:
                    side = "cut_tail"
                elif (forceable and not neg.in_zone(g, z.b_in, z.b_out) and
                      neg.can_stop(g, z.b_in, self.negotiator.p.evade_force_decel_share *
                                   g.max_decel)):
                    side = "run_in_front_forced"
                elif (g is main and who is alt and
                      self._latest_arrival(ego, z.a_in) >= g_out + behind_gap):
                    # Cut tail with a speed adjustment (Vu & Shimizu 2010):
                    # ego eases off with its comfortable braking, never below
                    # ``evade_min_speed``, and passes behind the left
                    # turner's tail without stopping. Only the earliest
                    # arrival counted before, which left the cut tail to the
                    # few riders who happened to arrive late enough.
                    side = "cut_tail"
                else:
                    return False, ("timing", g is main, g.turn, who is swept,
                                   neg.in_zone(g, z.b_in, z.b_out), g.speed < 0.5)
                if g is main and who is alt:
                    if side == "run_in_front_forced" or kind == "run_in_front_forced":
                        kind = "run_in_front_forced"
                    elif kind is None or kind == side:
                        kind = side
                    else:
                        kind = "cut_tail"
        if main is None:
            return True, "free"
        if kind is None:
            passed = any(z.b_out <= main.back for z in
                         self.zone_map.zones(alt.movement, main.movement))
            kind = "cut_tail" if passed else "swerve"
        return True, kind

    def _latest_arrival(self, ag, z_in):
        """Latest arrival at ``z_in`` without stopping: braking at the
        comfortable deceleration down to ``evade_min_speed``, then rolling."""
        distance = z_in - ag.front
        if distance <= 0.0:
            return 0.0
        v_min = self.negotiator.p.evade_min_speed
        v0 = max(ag.speed, v_min)
        b = max(ag.decel, 0.1)
        d_brake = (v0 * v0 - v_min * v_min) / (2.0 * b)
        if distance <= d_brake:
            return (v0 - math.sqrt(v0 * v0 - 2.0 * b * distance)) / b
        return (v0 - v_min) / b + (distance - d_brake) / v_min

    def _evade(self, agents, by_vid, stop, now):
        """Cut tail / run in front for straight-go group leaders.

        A through vehicle inside the junction that has to brake for a
        crossing left turner (or, since 29/11/2026, a U-turner: same
        propensities, an assumption) may, with the propensity of Vu & Shimizu (2010),
        move sideways to a band where it passes behind the left turner's tail
        or ahead of it without stopping. Candidate bands are 1..3 sublanes
        either side; the one needing the smallest deviation wins (maximum
        progress along the desired direction, Trinh et al. 2018). The lateral
        speed stays inside a heading cone (motorcycles +-30 deg as Trinh et
        al. 2018, cars +-0.2 rad as Kanagaraj & Treiber 2018), so a slow
        vehicle can only shift a little before the conflict.
        """
        sim = self.sim
        p = self.negotiator.p
        ag_by_vid = {ag.vid: ag for ag in agents}
        holders = {}
        for d in self.negotiator.last_decisions:
            if d.reason not in ("seam_follow", "diverge"):
                holders.setdefault(d.second, []).append(d.first)
        live = set(ag_by_vid)
        self._evade_seen = {k for k in self._evade_seen if k[0] in live}
        # Straight-go group leaders (Vu & Shimizu 2010): the front vehicle of
        # each bunch of through vehicles on a connector, a bunch joining
        # vehicles within ``group_gap`` (bumper gap) of the nearest member.
        # Only leaders cut the tail or run in front (and only their gap
        # events are counted); the riders bunched behind or beside them
        # follow.
        leaders = set()
        bunches = {}
        for g in agents:
            if g.turn == "through":
                bunches.setdefault(g.corridor, []).append(g)
        # Left-turning motorbikes held by a standing or creeping U-turner of
        # their arm (05/12/2026, ``uturn_creep_claim``) ride around it the same
        # way: behind its tail or in front of its nose. Their group leaders
        # are the front vehicles of the bunches of left turners per connector.
        left_riders = bool(p.uturn_creep_claim)
        if left_riders:
            for g in agents:
                if g.turn == "left":
                    bunches.setdefault(("left", g.corridor), []).append(g)
        for members in bunches.values():
            members.sort(key=lambda g: -g.front)
            min_back = math.inf
            for g in members:
                if min_back - g.front > p.group_gap:
                    leaders.add(g.vid)
                min_back = min(min_back, g.back)
        for ag in agents:
            left_rider = (left_riders and ag.turn == "left" and ag.motorbike)
            follower = (p.evade_followers and ag.turn == "through" and ag.motorbike and
                        ag.vid not in leaders)
            if ((ag.turn != "through" and not left_rider) or not ag.on_junction or
                    ag.vid not in holders or (ag.vid not in leaders and not follower)):
                continue
            v = by_vid[ag.vid]
            road = v.conn_road
            if (v.road != road or v.lane_change_progress < 1.0 or
                    v.speed < p.evade_min_speed or
                    v.leading_distance < (1.0 if follower else p.evade_leader_gap)):
                continue
            s_stop = stop[ag.vid][0]
            if not math.isfinite(s_stop):
                continue
            if s_stop - ag.front > v.speed * v.speed / (2.0 * max(v.decel, 0.1)) + 2.0 * v.speed + 3.0:
                continue  # not affected yet
            if left_rider:
                mains = [ag_by_vid[f] for f in holders[ag.vid]
                         if f in ag_by_vid and ag_by_vid[f].turn == "uturn" and
                         ag_by_vid[f].arm == ag.arm and
                         ag_by_vid[f].speed < p.uturn_creep_speed]
            else:
                mains = [ag_by_vid[f] for f in holders[ag.vid]
                         if f in ag_by_vid and ag_by_vid[f].turn in ("left", "uturn")]
            if not mains:
                continue
            main = min(mains, key=lambda g: abs(g.front))
            uturn_main = main.turn == "uturn"
            key = (ag.vid, main.vid)
            if key not in self._evade_seen and not follower:
                self._evade_seen.add(key)
                if left_rider:
                    self.evade_gap_events_left_uturn += 1
                else:
                    (self.evade_gap_events_uturn if uturn_main else self.evade_gap_events)[
                        "moto" if ag.motorbike else v.kind] += 1
            if ag.motorbike:
                p_cut, p_front = p.evade_cut_moto, p.evade_front_moto
            elif v.kind == "car":
                p_cut, p_front = p.evade_cut_car, p.evade_front_car
            else:
                p_cut, p_front = p.evade_cut_heavy, p.evade_front_heavy
            draw = self.negotiator._draw
            will_cut = draw("cut:" + ag.vid, main.vid) < p_cut
            will_front = draw("front:" + ag.vid, main.vid) < p_front
            if not (will_cut or will_front):
                continue
            allowed = set()
            if will_cut:
                allowed |= {"cut_tail", "swerve"}
            if will_front:
                allowed |= {"run_in_front", "run_in_front_forced"}
            n_lanes = sim._lane_count(road, v.kind)
            cur = v.current_lateral_shift
            lat_cap = 1.75 if v.occupied == 1 else 0.9
            cone = p.lateral_cone_moto if v.occupied == 1 else p.lateral_cone_car
            lat_speed = min(lat_cap, v.speed * math.tan(cone))
            prog = v.position - v.approach_end
            best = None
            for k in range(1, p.evade_max_sublanes + 1):
                for dl in (k, -k):
                    lane = v.lane + dl
                    if not 0 <= lane <= n_lanes - v.occupied:
                        continue
                    target = (lane + (v.occupied - 1) / 2.0) * SUBLANE_WIDTH
                    dist = abs(target - cur)
                    # Bezier lateral profile: peak rate 1.5 x mean rate.
                    duration = max(0.4, 1.5 * dist / max(lat_speed, 1e-6))
                    d_move = v.speed * duration
                    lo, hi = min(cur, target), max(cur, target)
                    room = True
                    for o in sim.vehicles:
                        if o is v or o.road != road:
                            continue
                        op = o.position - o.approach_end
                        ahead = op - prog
                        behind_reach = 1.0 + max(0.0, o.speed - v.speed) * duration
                        # A body ahead in the target band is in the way only
                        # if ego closes in on it during the move: one that
                        # keeps its speed (no stop target close ahead) is
                        # followed, not hit. Counting every body within the
                        # whole move as standing left almost no band free in
                        # a motorbike stream (30/11/2026 audit).
                        o_speed = o.speed
                        o_stop = stop.get(str(o.creation_id))
                        if (o_stop is not None and math.isfinite(o_stop[0]) and
                                o_stop[0] - (op + o.length / 2.0) <
                                o_speed * o_speed / (2.0 * max(o.decel, 0.1)) + o_speed * duration):
                            o_speed = 0.0
                        reach_ahead = (max(0.0, v.speed - o_speed) * duration + 1.0 +
                                       (o.length + v.length) / 2)
                        if not (-behind_reach - (o.length + v.length) / 2 < ahead <
                                reach_ahead):
                            continue
                        olo = min(o.current_lateral_shift, o.target_lateral_shift)
                        ohi = max(o.current_lateral_shift, o.target_lateral_shift)
                        if max(lo - ohi, olo - hi, 0.0) < (sim._half_width(v) +
                                                           sim._half_width(o) + LATERAL_CLEARANCE):
                            room = False
                            break
                    if not room:
                        continue
                    alt = replace(ag, movement=self._target_band(v, road, target),
                                  connector_shift=target, connector_span=(target, target))
                    q = 0.15
                    centre = round((lo + hi) / 2.0 / q) * q
                    extra = math.ceil(((hi - lo) / 2.0 + abs((lo + hi) / 2.0 - centre)) / 0.1) * 0.1
                    half = (self._body_half(v, road, cur) if v.occupied > 1
                            else v.half_width)
                    swept = replace(ag, movement=f"{road}#{centre:.2f}:{half + extra:.2f}",
                                    connector_shift=(lo + hi) / 2.0, connector_span=(lo, hi))
                    ok, kind = self._evade_clear(alt, ag, main, agents, d_move, swept,
                                                 force=will_front)
                    if ok and kind in allowed:
                        best = (lane, target, duration, kind, k)
                        break
                if best is not None:
                    break
            if best is None:
                continue
            lane, target, duration, kind, k = best
            v.lane_change_from = v.lane
            v.lane = lane
            v.start_lateral_shift = cur
            v.target_lateral_shift = target
            v.lane_change_progress = 0.0
            v.time_since_lane_change = 0.0
            v.lateral_duration = duration
            v.evading = True
            if kind == "run_in_front_forced":
                self.negotiator._conceded.add((main.vid, ag.vid))
                kind = "run_in_front"
            if left_rider:
                stats = self.negotiator.stats
                stats["uturn_left_evade"] = stats.get("uturn_left_evade", 0) + 1
                stats[f"uturn_left_evade_{kind}"] = stats.get(f"uturn_left_evade_{kind}", 0) + 1
                self.evade_events_left_uturn.append((now, v.creation_id, kind, True, k))
                continue
            self.negotiator.stats[kind] = self.negotiator.stats.get(kind, 0) + 1
            (self.evade_events_uturn if uturn_main else self.evade_events).append(
                (now, v.creation_id, kind, v.occupied == 1, k))

    # ---------------------------------------------------------- overtaking
    # Least gain in acceleration (m/s2), as for a voluntary lane change.
    OVERTAKE_GAIN = 0.8
    # Room left on the connector after the move, beyond the braking distance (m).
    OVERTAKE_ROOM = 2.0
    # Vehicles on the approach count from this far before the stop line (m).
    OVERTAKE_SEAM = 12.0

    def _overtake(self, agents, by_vid, stop):
        """Overtaking inside the junction (23/12/2026).

        A motorbike on its connector behind a slower vehicle of its own stream
        looks 1 to ``evade_max_sublanes`` sublanes either side, nearest first.
        It moves when the gaps in the new band pass the test of the approaches,
        its car-following acceleration gains ``OVERTAKE_GAIN``, nobody is in the
        way of the sideways move, and it can pass every crossing vehicle in the
        new band without a stop (``_evade_clear``, the test of an evasion). The
        lateral speed stays in the heading cone."""
        sim = self.sim
        p = self.negotiator.p
        turns = (("through",) if p.overtake else ()) + (("left",) if p.overtake_left else ())
        tan_cone = math.tan(p.lateral_cone_moto)
        streams = {}  # connector -> (vehicle, progress, lowest and highest offset) on it

        def stream(road, arm):
            found = streams.get(road)
            if found is None:
                found = streams[road] = []
                for o in sim.vehicles:
                    at, lo, hi = o.position - o.approach_end, o.current_lateral_shift, o.target_lateral_shift
                    if o.road != road:
                        # Not across the stop line yet: where it will be on this connector.
                        if o.arm != arm or o.road != o.in_road or at < -self.OVERTAKE_SEAM:
                            continue
                        (along, lo), hi = (sim._continuous_seam_pose(o.road, road, lo),
                                           sim._continuous_seam_pose(o.road, road, hi)[1])
                        at += along
                    found.append((o, at, min(lo, hi), max(lo, hi)))
            return found

        for ag in agents:
            if (not ag.motorbike or ag.turn not in turns or not ag.on_junction or ag.passive or
                    ag.speed < p.evade_min_speed):
                continue
            v = by_vid[ag.vid]
            road = v.conn_road
            if (v.road != road or v.lane_change_progress < 1.0 or
                    v.time_since_lane_change < self.filter_cooldown):
                continue
            leader = by_vid.get(str(sim._leader_by_vid.get(v.creation_id)))
            if leader is None or leader.conn_road != road or leader.road != road:
                continue
            speed = v.speed
            limit = min(sim._box_speed(v.arm), sim._curve_speed_cap(v))
            gap = v.leading_distance
            if leader.speed >= 0.92 * limit or gap > max(12.0, 3.0 * speed):
                continue
            brake = speed * speed / (2.0 * max(v.decel, 0.1))
            s_stop = stop[ag.vid][0]
            if math.isfinite(s_stop) and s_stop - ag.front < brake + speed:
                continue  # held by a crossing vehicle: filtering or evasion
            prog = v.position - v.approach_end
            cur = v.current_lateral_shift
            half = sim._half_width(v)
            lat_speed = min(1.75, speed * tan_cone)
            left_over = v.connector_end - v.position - brake - self.OVERTAKE_ROOM
            now_acc = sim._idm(v, gap, leader.speed)
            last = sim._lane_count(road, v.kind) - v.occupied
            best = None
            for k in range(1, p.evade_max_sublanes + 1):
                found = []
                for lane in (v.lane + k, v.lane - k):
                    if not 0 <= lane <= last:
                        continue
                    target = (lane + (v.occupied - 1) / 2.0) * SUBLANE_WIDTH
                    # Bezier lateral profile: peak rate 1.5 x mean rate.
                    duration = max(0.4, 1.5 * abs(target - cur) / lat_speed)
                    if speed * duration > left_over:
                        continue
                    lo, hi = min(cur, target), max(cur, target)
                    front = back = math.inf
                    ahead = behind = None
                    room = True
                    for o, at, olo, ohi in stream(road, v.arm):
                        if o is v:
                            continue
                        delta = at - prog
                        sep = abs(delta) - (o.length + v.length) / 2.0
                        reach = half + sim._half_width(o) + LATERAL_CLEARANCE
                        if max(lo - ohi, olo - hi, 0.0) < reach:
                            closing = max(0.0, speed - o.speed if delta > 0.0 else o.speed - speed)
                            if sep - closing * duration < max(0.5, min(v.gap, o.gap)):
                                room = False
                                break
                        if max(target - ohi, olo - target, 0.0) < reach:
                            if delta > 0.0:
                                if sep < front:
                                    front, ahead = sep, o
                            elif sep < back:
                                back, behind = sep, o
                    if not room:
                        continue
                    if front < (v.gap + speed * v.headway +
                                (max(0.0, (speed - ahead.speed) * 1.2) if ahead is not None else 0.0)):
                        continue
                    if behind is not None and back < (
                            behind.gap + behind.speed * behind.headway +
                            max(0.0, (behind.speed - speed) * 1.5 + 1.0)):
                        continue
                    gain = sim._idm(v, front, ahead.speed if ahead is not None else 0.0) - now_acc
                    if gain >= self.OVERTAKE_GAIN:
                        found.append((gain, lane, target, duration, lo, hi))
                found.sort(reverse=True)
                for gain, lane, target, duration, lo, hi in found:
                    alt = replace(ag, movement=self._target_band(v, road, target),
                                  connector_shift=target, connector_span=(target, target))
                    q = 0.15
                    centre = round((lo + hi) / 2.0 / q) * q
                    extra = math.ceil(((hi - lo) / 2.0 + abs((lo + hi) / 2.0 - centre)) / 0.1) * 0.1
                    swept = replace(ag, movement=f"{road}#{centre:.2f}:{v.half_width + extra:.2f}",
                                    connector_shift=(lo + hi) / 2.0, connector_span=(lo, hi))
                    if self._evade_clear(alt, ag, None, agents, speed * duration, swept)[0]:
                        best = (lane, target, duration)
                        break
                if best is not None:
                    break
            if best is None:
                continue
            v.lane_change_from = v.lane
            v.lane, v.target_lateral_shift, v.lateral_duration = best
            v.start_lateral_shift = cur
            v.lane_change_progress = 0.0
            v.time_since_lane_change = 0.0
            v.evading = True
            self.overtakes += 1

    # ------------------------------------------------- left riders: shift
    # Seconds since the last lateral move of the rider (the gap seeking of the
    # approach uses the same).
    LEFT_SHIFT_COOLDOWN = 0.8
    # A rider already on its connector still shifts while its centre is within
    # this many metres of the stop line ("just past it").
    LEFT_SHIFT_PAST_LINE = 5.0

    def _side_of(self, g, m):
        """+1 when the path of the U-turner ``m`` starts to the left of the
        heading of the rider ``g``, -1 when it starts to the right, 0 when it
        starts within 0.3 m of it (or the pose is unknown). Sublane indices grow
        to the left. The start of the path, at the stop line, not the body: a
        U-turner ahead on its curve says nothing about the side it holds."""
        if g.xy is None or g.heading is None:
            return 0
        x0, y0 = self.zone_map.sample(m.movement).points[0]
        cross = g.heading[0] * (y0 - g.xy[1]) - g.heading[1] * (x0 - g.xy[0])
        return 1 if cross > 0.3 else (-1 if cross < -0.3 else 0)

    def _body_in_zone(self, m, movement, front):
        """The body of ``m`` is in a zone of ``movement`` that a vehicle with its
        front at ``front`` has not reached yet (the test of the left-block
        metric of the probes)."""
        for z in self.zone_map.zones(m.movement, movement):
            if m.front > z.a_in and m.front - m.length < z.a_out and front < z.b_in:
                return True
        return False

    def _side_clear(self, v, shifts, duration):
        """No body on the road of ``v`` is in the way of its sideways move over
        the lateral positions ``shifts`` (the sublane centres it passes, the
        last one its target): a body is in the way when it is close in the road
        direction (two standing bodies need the smaller jam gap less 5 cm, moving
        ones one metre, less the closing in ``duration``) and its lateral extent, widened by the
        half widths and the clearance, covers one of them (the check ``_move``
        makes at every tick of a lateral move; the sublane the rider leaves is
        not checked, so the queue in front of and behind it does not count)."""
        sim = self.sim
        half = sim._half_width(v)
        for o in sim.vehicles:
            if o is v or o.road != v.road:
                continue
            ahead = o.position - v.position
            sep = abs(ahead) - (o.length + v.length) / 2.0
            closing = max(0.0, (v.speed - o.speed) if ahead > 0.0 else (o.speed - v.speed))
            if v.speed < 0.5 and o.speed < 0.5:
                # Two standing bodies: the smaller jam gap less 5 cm, as the
                # impatient lane changes of ``_choose_lane`` accept.
                need = min(v.gap, o.gap) - 0.05
            else:
                need = max(1.0, v.gap, o.gap)
            if sep - closing * duration >= need:
                continue
            o_lo = min(o.current_lateral_shift, o.target_lateral_shift)
            o_hi = max(o.current_lateral_shift, o.target_lateral_shift)
            reach = half + sim._half_width(o) + LATERAL_CLEARANCE
            if any(max(t - o_hi, o_lo - t, 0.0) < reach for t in shifts):
                return False
        return True

    def _left_shift(self, agents, by_vid, now):
        """A standing left motorbike rides around a standing U-turner
        (``uturn_left_shift``, 05/12/2026).

        Who: a motorbike that turns left, on its approach (before its stop line
        or with its nose just over it) or on its connector within
        ``LEFT_SHIFT_PAST_LINE`` m of the line, slower than 0.5 m/s, with a
        same-arm U-turner slower than ``uturn_creep_speed`` in a zone of its
        left-turn path (``_body_in_zone``). It need not be the one that holds
        it: of the 50 such episodes of seed 1 (probes of 05/12/2026) 35 were
        held by the U-turner and 15 by the vehicle ahead, and 49 began on the
        approach, 0.5 to 11 m before the line.
        Where to: the nearest sublane (+-1, then +-2; the side away from the
        U-turner first) that is inside the left-turn corridor of the approach
        (``LeVanLuongSimulator._left_corridor``, which is what
        ``_route_target_lane`` uses; on the connector the approach sublane it
        leads back to), is free of other bodies (``_side_clear``) and whose
        left-turn path, followed through the seam like that of any approach
        vehicle (``_band_path``), meets no zone with the body of any U-turner
        that blocks the rider now.
        How: the lateral machinery of the simulator (target shift, Bezier
        progress, heading cone and the walk of a standing rider, the sweep
        check of ``_move``); the movement and the connector of the rider follow
        its new sublane as they do for every vehicle. Once per rider and
        blocking U-turner, after ``LEFT_SHIFT_COOLDOWN``. Cars and heavy
        vehicles wait. Why here: the zones, the bodies of the U-turners and the
        counters are the negotiator's; ``_filter`` and ``_evade`` work on the
        connector only and not for the "diverge" zones that hold these riders
        (the ``left_rider`` branch of ``_evade`` never fires), and the approach
        lane changes of ``_choose_lane`` know nothing of zones."""
        sim = self.sim
        p = self.negotiator.p
        seen = self.__dict__.setdefault("_left_shift_seen", set())
        live = {ag.vid for ag in agents}
        if seen:
            self._left_shift_seen = seen = {k for k in seen if k[0] in live}
        uturners = [m for m in agents if m.turn == "uturn" and m.on_junction and
                    m.speed < p.uturn_creep_speed]
        if not uturners:
            return
        given_up = getattr(sim, "_merge_given_up", ())
        for g in agents:
            if g.turn != "left" or not g.motorbike or g.speed >= 0.5:
                continue
            v = by_vid[g.vid]
            on_conn = v.road == v.conn_road
            if ((v.road != v.in_road and
                 not (on_conn and v.position - v.approach_end <= self.LEFT_SHIFT_PAST_LINE)) or
                    v.lane_change_progress < 1.0 or
                    v.time_since_lane_change < self.LEFT_SHIFT_COOLDOWN or
                    v.creation_id in given_up):
                continue
            blockers = [m for m in uturners
                        if m.arm == g.arm and self._body_in_zone(m, g.movement, g.front)]
            if not blockers or all((g.vid, m.vid) in seen for m in blockers):
                continue
            fresh = next(m for m in blockers if (g.vid, m.vid) not in seen)
            order = (1, -1, 2, -2) if self._side_of(g, fresh) < 0 else (-1, 1, -2, 2)
            n_lanes = sim._lane_count(v.road, v.kind)
            first, last = sim._left_corridor(sim._lane_count(v.in_road, v.kind), v.occupied)
            base = v.conn_road
            half = self._body_half(v, base, 0.0)
            best = None
            for k in order:
                lane = v.lane + k
                if not 0 <= lane <= n_lanes - v.occupied:
                    continue
                target = (lane + (v.occupied - 1) / 2.0) * SUBLANE_WIDTH
                if on_conn:
                    # The approach sublane the connector sublane comes from.
                    shift_in = sim._inverse_seam_shift(v.in_road, base, target)
                    approach_lane = int(round(shift_in / SUBLANE_WIDTH - (v.occupied - 1) / 2.0))
                else:
                    approach_lane = lane
                if not first <= approach_lane <= last:
                    continue
                duration = v.lane_change_duration(abs(target - v.current_lateral_shift))
                step = 1 if k > 0 else -1
                passed = [(v.lane + j * step + (v.occupied - 1) / 2.0) * SUBLANE_WIDTH
                          for j in range(1, abs(k) + 1)]
                if not self._side_clear(v, passed, duration):
                    continue
                shift = target if on_conn else sim._continuous_seam_pose(v.in_road, base, target)[1]
                alt = self._band_id(base, shift, shift, half)
                if any(self._body_in_zone(m, alt, g.front) for m in blockers):
                    continue
                best = (lane, target, duration, k)
                break
            if best is None:
                continue
            lane, target, duration, k = best
            v.lane_change_from = v.lane
            v.lane = lane
            v.start_lateral_shift = v.current_lateral_shift
            v.target_lateral_shift = target
            v.lane_change_progress = 0.0
            v.time_since_lane_change = 0.0
            v.lateral_duration = duration
            for m in blockers:
                seen.add((g.vid, m.vid))
            stats = self.negotiator.stats
            stats["uturn_left_shift"] = stats.get("uturn_left_shift", 0) + 1
            key = f"uturn_left_shift_k{k:+d}"
            stats[key] = stats.get(key, 0) + 1
            if on_conn:
                stats["uturn_left_shift_conn"] = stats.get("uturn_left_shift_conn", 0) + 1
            self.__dict__.setdefault("left_shift_events", []).append(
                (now, v.creation_id, fresh.vid, k,
                 round(v.approach_end - v.position - v.length / 2.0, 2)))

if __package__:
    from ._native import load_if_built
    load_if_built(__name__, __file__)
