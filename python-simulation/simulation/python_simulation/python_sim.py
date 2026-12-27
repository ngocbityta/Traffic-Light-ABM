#!/usr/bin/env python3
"""GeoJSON-backed Python simulator for the Le Van Luong GAML layout.

Road lengths, sublane counts, turns, signal cycle and arrival probabilities
come directly from the current GeoJSON and LeVanLuong.gaml.  Vehicle motion
uses ported IDM and MOBIL rules; paired benchmarks still quantify remaining
individual-vehicle differences.

`LeVanLuongSimulator(mode="safe")` preserves the simulator's additional road
and spawn safety rules. Set `mode="gama_2025_6_4"` to use the installed GAMA
2025.6.4 IDM/MOBIL, startup registration and node transition behavior for
paired demand replay. Safe mode remains the default. Unpaired random arrivals
use Python's RNG and are not a deterministic GAMA spawn replay.
"""

import argparse
import bisect
import csv
import hashlib
import json
import math
import random
import sys
from dataclasses import fields
from copyreg import __newobj__
from functools import cached_property, lru_cache
from pathlib import Path

if __package__:
    from python_simulation.gama_2025_idm_mobil import (
        Candidate as GamaCandidate, IDMParams as GamaIDMParams,
        MobilParams as GamaMobilParams, choose_lane as gama_choose_lane,
        idm_acceleration as gama_idm_acceleration,
    )
    from python_simulation.gama_2025_transition import transition_at_node
    from python_simulation.safe_startup import (
        SafeStartupScheduler, StartupVehicle,
    )
else:  # Support `python python-simulation/simulation/python_simulation/python_sim.py` and legacy imports.
    from gama_2025_idm_mobil import (
        Candidate as GamaCandidate, IDMParams as GamaIDMParams,
        MobilParams as GamaMobilParams, choose_lane as gama_choose_lane,
        idm_acceleration as gama_idm_acceleration,
    )
    from gama_2025_transition import transition_at_node
    from safe_startup import SafeStartupScheduler, StartupVehicle

try:
    from .vehicle_geometry import LATERAL_CLEARANCE, Road as GeometryRoad, SUBLANE_WIDTH
    from .junction_conflicts import (ConflictEngine, ConflictMap, Movement,
                                    MovementRequest)
    from .junction_negotiation import SimulatorAdapter
    from .vehicle_geometry import footprint as body_polygon, polygons_overlap
    from .vehicle_geometry import Pose
except ImportError:
    from vehicle_geometry import LATERAL_CLEARANCE, Road as GeometryRoad, SUBLANE_WIDTH
    from junction_conflicts import ConflictEngine, ConflictMap, Movement, MovementRequest
    from junction_negotiation import SimulatorAdapter
    from vehicle_geometry import footprint as body_polygon, polygons_overlap
    from vehicle_geometry import Pose


if __package__:
    from .four_wheel_gap import GapSeeking
    from ._native import ROOT
else:
    from four_wheel_gap import GapSeeking
    ROOT = Path(__file__).resolve().parent
ARMS = ("NE", "SE", "SW", "NW")
# The BRT paint starts just after the crosswalk, before the exit road's
# reference seam. On these two left turns the innermost nominally legal
# connector lane lets a four-wheel body swing into the painted strip before
# that seam. Keep one extra connector cell clear for those bodies; this
# does not reserve another cell on the exit or restrict motorcycles.
BRT_LEFT_BODY_CLEARANCE = frozenset(("NW_NE", "SE_SW"))
# Extra lateral margin on top of the 1 discrete cleared cell (0.80 m) so the
# 9 m two-axle heavy vehicle's rear-axle off-tracking clears the pre-seam BRT
# paint on NW_NE/SE_SW (0 overlap from 0.12 m; 0.20 m = 1.00 m total buffer,
# under the prior 1.05 + 0.10 = 1.15 m, and leaves >= 0.20 m to adjacent lanes).
BRT_LEFT_BODY_MARGIN = 0.20
_BASE_CONFLICT_CACHE: dict[bytes, ConflictMap] = {}
DT = 0.2
SEAM_FOLLOW_DISTANCE = 40.0
STOP_MARGIN = 0.5
# Temporarily OFF (30/11/2026): lateral motion runs as on ``main`` (timed
# move, also at standstill, blocked only where it would overlap a body). With
# the tie on, the queue moves of ``main`` (gap seeking, rows, corridor pass,
# finishing a change behind a standing body) start while the rider stands
# close behind its leader; it has no room to move forward, so the move never
# advances: 6 tests failed and more vehicles stood long in the box. See
# ``python-simulation/LOI_DA_BIET.md``, section 1. The constants below,
# ``_lateral_step`` and ``filter_min_speed`` apply only when this is True.
LATERAL_FORWARD_TIE = False
# Lateral motion is tied to forward motion (safe mode, 29/11/2026): in a tick
# a vehicle moves sideways at most tan(delta_max) times the distance it moved
# forward, delta_max the heading cone of the evasion model (motorcycles
# +-30 deg, Trinh et al. 2018; cars and heavy vehicles +-0.2 rad, Kanagaraj &
# Treiber 2018). A vehicle standing still does not slide sideways.
LATERAL_TAN_MOTO = math.tan(0.5236)
LATERAL_TAN_CAR = math.tan(0.2)
# Speed (m/s) from which a voluntary lateral move (lane change, queue
# filtering, lach in the junction) may start; mandatory corridor merges may
# start at any speed but advance only with forward motion. Assumption.
LATERAL_START_SPEED_MOTO = 1.0
LATERAL_START_SPEED_CAR = 2.0
# Standing this long (s) half-way through a lateral move, a vehicle finishes
# it slowly (the former 25 % rate) if the target band is free: a change
# frozen at standstill straddles two corridors (``lateral_fallback_moves``).
LATERAL_FALLBACK_AFTER = 10.0
# A stationary entry grant older than this is withdrawn and re-requested.
TOKEN_STALL_LIMIT = 2.0
TOKEN_STALL_COOLDOWN = 1.0
# Seconds a vehicle waiting to merge into its route corridor needs before it
# accepts the minimum physical gap (forced/courtesy merge, cf. SUMO
# lcAssertive/impatience). Behavioural assumption, not calibrated.
MERGE_PATIENCE = 8.0
# Fixed signal plan (s of green per phase, yellow carved from its end; 90 s
# cycle, no all-red). LVL serves NE/SW (Le Van Luong), HDT serves NW/SE
# (Hoang Dao Thuy). The HDT approaches are narrower (11-12 sublanes, 8-9
# sublane connectors) and discharge fewer vehicles per green second: with
# the old 50/40 plan at 3,000 veh/h per approach the NW and SE queues kept
# growing while NE and SW cleared (30/11/2026, splits 50/40 to 40/50, see
# reports/fixed_split_20261130; then 45/45). 01/12/2026: 43/47. At 3,000
# veh/h, 1.5 % heavy, seeds 1-3, 900 s, mean delay to the stop line NE / SW
# / NW / SE 31.4 / 29.8 / 28.8 / 28.3 s (45/45: 33.7 / 29.5 / 29.2 / 30.4;
# 44/46: 32.5 / 29.8 / 28.2 / 28.6). A 3 s all-red (FIXED_ALL_RED) halved
# the time the first vehicles of a new green stand at the line behind
# vehicles still clearing the junction, but is off at the user's request.
# 17/12/2026: 47/43, the other way round, at the user's request. The video
# of the site (12:50-13:10) shows Le Van Luong carrying more traffic than
# Hoang Dao Thuy: 3,542 and 4,063 veh/h on NE and SW against 2,237 and
# 1,829 veh/h on SE and NW; with 43 s the SW approach could not take its
# demand. The 43/47 split above was tuned for equal flows on all arms.
FIXED_GREEN_LVL = 47.0
FIXED_GREEN_HDT = 43.0
FIXED_ALL_RED = 0.0
# Video-observed signal plan at Le Van Luong - Hoang Dao Thuy (17/12/2026):
# NE and SW (LVL) share 55 s pure green for through, left and U-turn;
# HDT runs staggered greens: NW through 25 s, NW left/U-turn 45 s, and
# immediately after NW through turns red (at 25 + yellow s), SE turns green
# for 25 s (through + left + U-turn), overlapping NW left/U-turn.
VIDEO_LVL_GREEN = 55.0
VIDEO_NW_THROUGH_GREEN = 25.0
VIDEO_NW_LEFT_GREEN = 45.0
VIDEO_SE_GREEN = 25.0
DEFAULT_SPLIT_HDT_TIMING = (
    VIDEO_LVL_GREEN,
    VIDEO_NW_THROUGH_GREEN,
    VIDEO_NW_LEFT_GREEN,
    VIDEO_SE_GREEN,
)

# Quick lateral moves of motorbikes (``quick_lateral``, 29/11/2026). Below
# MOTO_LATERAL_SPEED a motorbike's sideways move runs at
# max(MOTO_LATERAL_FLOOR, speed / MOTO_LATERAL_SPEED) of its full rate,
# instead of max(0.25, speed / 3 m/s) for filtering moves: a standing rider
# shifted one sublane in 4.2 s, so queues stayed in single file for seconds
# after a gap opened beside them. With these values one sublane takes 1.8 s
# standing and 1.1 s from 2 m/s. Behavioural assumption, not calibrated.
MOTO_LATERAL_SPEED = 2.0
MOTO_LATERAL_FLOOR = 0.6
# Heading cone of optional sideways moves (``heading_cone``, 30/11/2026).
# A vehicle moves sideways at most ``slope`` metres per metre it rolls
# forward: motorcycles within +-30 deg (Trinh et al. 2018), cars and trucks
# within +-0.3 rad (a crawling car at near full lock; Kanagaraj & Treiber
# 2018 give 0.2 rad in flowing traffic). A standing rider may still walk
# the bike sideways at MOTO_SHUFFLE_SPEED; a standing car does not move
# sideways. Before, a standing rider slid one sublane in 1.8 s with its
# body straight ("moonwalk"). Mandatory corridor merges use the same cone
# (cars a wider one, CAR_MERGE_SLOPE) since 01/12/2026.
MOTO_HEADING_SLOPE = math.tan(math.radians(30.0))
CAR_HEADING_SLOPE = math.tan(0.3)
MOTO_SHUFFLE_SPEED = 0.5
# Only a STANDING rider walks the bike sideways (``moto_shuffle_standing_only``,
# 04/12/2026, off by default: the shuffle at every speed is a speed-dependent
# heading cone, atan(tan 30 deg + 0.5 / v), 47 deg at 1 m/s and 34 deg at
# 5 m/s, which matches field data of slow riders: R about 1.3 m, up to 66 deg/s).
# Standing = both the speed at the start and at the end of the
# tick below 0.3 m/s (about 1 km/h: the rider still has a foot down; above it
# the bike rolls and only the cone applies). Before, the shuffle was added at
# every speed, so a moving rider slid up to 58 deg off its path at 0.5 m/s and
# traces showed 90 deg slides.
MOTO_SHUFFLE_MAX_SPEED = 0.3
# Mandatory corridor merges of cars: up to 0.45 rad from the path heading
# (a crawling car at full lock). Trucks and buses keep CAR_HEADING_SLOPE:
# their rigid body yaws about the rear axle.
CAR_MERGE_SLOPE = math.tan(0.45)
# How far into an exit (m) the vehicles still on its connectors count as
# followers of a lane change (``_neighbors``).
EXIT_FOLLOWER_REACH = 25.0
# A car standing this long early in its gap path, with more room in its own
# band than in the target band, steers back (four_wheel_gap, 01/12/2026).
GAP_PATH_ABORT_AFTER = 2.0
# Gap seeking in an approach queue (``gap_seek``, 28/11/2026). A slow or
# standing motorbike held right behind a slow leader moves one or two
# sublanes sideways when there is clearly more free road ahead there, on red
# and on green, so riders fill the width of their corridor instead of
# waiting in single file behind each other (lateral gap selection of
# filtering motorcycles, Lee, Polak & Bell 2009). Thresholds are behavioural
# assumptions, not calibrated.
GAP_SEEK_SPEED = 5.0    # m/s: fastest rider that still filters in a queue
GAP_SEEK_RANGE = 60.0   # m before the stop line
GAP_SEEK_LEADER = 8.0   # m: bumper gap to a slow leader (< 2 m/s) that holds it
GAP_SEEK_GREEN_ROOM = 8.0  # m to the stop line the move needs on green


# Random U-turn exit lane (30/11/2026, MO_HINH_QUAY_DAU.md section 4.2): the
# exit sublane e is at most this many sublanes beyond the nearest feasible one.
UTURN_DELTA_MAX = 3
# Smallest start sublane j (counted from the median) of a U-turning car per
# arm (06/12/2026): cars start two sublanes off the median on every arm. At
# NE and SW (wide medians, about 7.8 m) this is the owner's choice; at SE and
# NW it keeps the start lane the old 6.4 m gate produced (j = 2) while the
# exit is now drawn from the central pool (``_uturn_options``).
UTURN_CAR_MIN_START = {"NE": 2, "SE": 2, "SW": 2, "NW": 2}


def uturn_connector_id(arm, k):
    """U-turn connector with exit offset ``k`` sublanes (build_layout.py);
    shared by every vehicle type, which differ in the k they use."""
    return f"{arm}_{arm}_k{k}"


def uturn_car_exit_pool(n_out, occupied=3):
    """Leftmost sublanes e of the central exit sublane groups a U-turning car may use.

    The pool is the group centred on the outgoing road and one group either
    side (06/12/2026). Groups that touch either of the two innermost or two
    outermost sublanes are left out: those lanes stay for motorbikes. The
    car occupies ``occupied`` adjacent sublanes, so its exit span is
    ``(e, e + occupied - 1)``.
    """
    centre = (n_out - occupied) // 2
    reserved = set(range(2)) | set(range(n_out - 2, n_out))
    pool = []
    for e in (centre - 1, centre, centre + 1):
        if (0 <= e <= n_out - occupied and
                not set(range(e, e + occupied)) & reserved):
            pool.append(e)
    return pool


def uturn_exit_weights(exits, q):
    """P(e) proportional to q**(e - e_min) over the exit sublanes ``exits``
    (truncated geometric law; q = 0: always the nearest exit)."""
    return [q ** (e - exits[0]) for e in exits]


# Sublanes in one physical lane of about 3.2 m (4 at 0.80 m, 3 at 1.05 m).
LANE_SUBLANES = max(1, int(round(3.2 / SUBLANE_WIDTH)))


@lru_cache(maxsize=256)
def turn_lane_bounds(lane_count, occupied, maneuver):
    """Turn corridors and the required through queue corridor, from the right curb.

    A U-turn queues in the left-turn corridor; the simulator narrows it to
    the sublane of the vehicle's own exit option (``_uturn_options``).
    """
    # (20/12/2026) The corridors are physical lanes of about 3.2 m
    # (``LANE_SUBLANES`` sublanes), not a fixed number of sublanes. With the
    # 0.80 m sublanes a bus (4 sublanes) in the old 3-sublane right corridor
    # reached into the through corridor, stopped behind a through car and
    # held every right turner behind it for whole cycles. The right corridor
    # is a quarter of the width but at least one lane; the left corridor is
    # one lane at the inner edge; through vehicles queue between them.
    last = lane_count - occupied
    right_band = max(lane_count // 4, LANE_SUBLANES)
    left_band_first = max(0, lane_count - LANE_SUBLANES)
    if maneuver == "right":
        # Four-wheel right turners keep to the kerb side of the right
        # corridor, clear of the sublane shared with through motorbikes.
        reach = right_band - occupied - (1 if occupied > 1 else 0)
        return 0, min(last, max(0, reach))
    if maneuver in ("left", "uturn"):
        return min(last, left_band_first), last
    # A through vehicle must not queue in the left-turn corridor. Through
    # motorbikes share the outer sublane of the right corridor (20/12/2026,
    # Khai: riders queue up to the kerb lane at red); the kerb-side sublanes
    # stay free for right turners, which may go on red.
    first = min(last, right_band - (1 if occupied == 1 else 0))
    final = max(first, min(last, left_band_first - occupied))
    return first, final


class _SeamFollowIndex:
    """Candidates per approach and 40 m query cell, in simulation order."""

    def __init__(self, vehicles):
        self.by_arm = {}
        for order, vehicle in enumerate(vehicles):
            if vehicle.road not in (vehicle.in_road, vehicle.conn_road):
                continue
            cells = self.by_arm.setdefault(vehicle.arm, {})
            cell = math.floor(vehicle.position / SEAM_FOLLOW_DISTANCE)
            # A follower in either of these cells can see this vehicle.
            cells.setdefault(cell - 1, []).append(order)
            cells.setdefault(cell, []).append(order)

    def update(self, order, vehicle, old_cell):
        new_cell = (math.floor(vehicle.position / SEAM_FOLLOW_DISTANCE)
                    if vehicle.road != vehicle.out_road else None)
        if new_cell == old_cell:
            return
        cells = self.by_arm[vehicle.arm]
        for cell in (old_cell - 1, old_cell):
            cells[cell].remove(order)
        if new_cell is not None:
            for cell in (new_cell - 1, new_cell):
                bisect.insort(cells.setdefault(cell, []), order)


def _replace_sorted(entries, old_entry, new_entry):
    """Move one existing entry, usually without passing another vehicle."""
    index = bisect.bisect_left(entries, old_entry)
    if ((index == 0 or entries[index - 1] < new_entry) and
            (index + 1 == len(entries) or new_entry < entries[index + 1])):
        entries[index] = new_entry
    else:
        del entries[index]
        list.insert(entries, bisect.bisect_left(entries, new_entry), new_entry)


class _RoadIndex:
    """Vehicles on one road sorted by road progress (one entry per vehicle).

    Maintained automatically by ``_Sublane`` inserts/pops, so every existing
    ``bisect.insort``/``pop`` site in ``_move`` keeps it current. It is used
    only as a candidate filter in front of the original pairwise predicates;
    a ``margin`` keeps the candidate set a strict superset.
    """
    __slots__ = ("entries", "counts")

    def __init__(self):
        self.entries = []
        self.counts = {}

    def add(self, entry):
        key = (entry[0], entry[1])
        count = self.counts.get(key, 0)
        if not count:
            bisect.insort(self.entries, entry)
        self.counts[key] = count + 1

    def discard(self, entry):
        key = (entry[0], entry[1])
        count = self.counts.get(key, 0)
        if count > 1:
            self.counts[key] = count - 1
            return
        self.counts.pop(key, None)
        index = bisect.bisect_left(self.entries, key)
        if (index < len(self.entries) and self.entries[index][0] == key[0]
                and self.entries[index][1] == key[1]):
            del self.entries[index]

    def move(self, lanes, footprint, old_entry, new_entry):
        if old_entry[0] == new_entry[0]:
            return
        for sublane in footprint:
            _replace_sorted(lanes[sublane], old_entry, new_entry)
        _replace_sorted(self.entries, old_entry, new_entry)
        self.counts[new_entry[:2]] = self.counts.pop(old_entry[:2])

    def window(self, low, high):
        """Vehicles whose indexed progress lies in ``[low, high]``."""
        entries = self.entries
        start = bisect.bisect_left(entries, (low, -1))
        out = []
        for index in range(start, len(entries)):
            if entries[index][0] > high:
                break
            out.append(entries[index][2])
        return out


class _Sublane(list):
    """Sorted sublane list that mirrors inserts/pops into its road index."""
    __slots__ = ("road_index",)

    def __init__(self, road_index):
        super().__init__()
        self.road_index = road_index

    def insert(self, index, entry):
        list.insert(self, index, entry)
        self.road_index.add(entry)

    def pop(self, index=-1):
        entry = super().pop(index)
        self.road_index.discard(entry)
        return entry


# Stop-or-go decision at yellow onset: binary logit, Point Data Model of
# Chauhan, Dhamaniya & Arkatkar (2022), Transportation Research Part F 89,
# 222-235, Table "Model coefficients ... Point Data Model". U_pass =
# 4.518 + 0.106 v[m/s] - 0.083 x[m] + vehicle class + lane position (base:
# motorised two-wheeler, kerb-side lane). Indian data (left-hand traffic,
# mixed 2W-dominant flow); transferability to Hanoi is an assumption.
CHAUHAN2022_PDM = {
    "constant": 4.518165, "speed": 0.106, "distance": -0.083,
    "car": -1.068, "median_lane": -1.049, "intermediate_lane": -0.923,
    # "Bus & LCV" class of the same table (z = -1.55, p = 0.121: the paper
    # keeps it although it is not significant at the 5 % level).
    "heavy": -1.471,
}
# Above this deceleration a "stop" is physically infeasible -> the vehicle goes.
# (Chauhan et al. report decelerations down to about -6 m/s^2 in the amber.)
STOP_GO_MAX_DECEL = 6.0
# Beyond this distance from the stop line at yellow the vehicle simply stops.
STOP_GO_MAX_DISTANCE = 150.0

# Yellow as the law reads it (``yellow_rule="law"``, default): Luat Trat tu,
# an toan giao thong duong bo 2024 (36/2024/QH15), art. 11(4): on yellow a
# vehicle must stop before the stop line unless it is already on or past
# it; running it is fined as running a red (Nghi dinh 168/2024/ND-CP). A
# vehicle goes on only if it cannot stop: after the brake response time it
# would need more than its hardest stop (STOP_GO_MAX_DECEL for cars and
# motorbikes, scaled by the SUMO decel ratio for trucks and buses).
# Brake response 1.00 s: mean of 2,458 first-to-stop vehicles, McGee, Moriarty,
# Gates et al. (2012), equal to the ITE default.
YELLOW_BRAKE_RESPONSE = 1.0
# A vehicle that stands before its stop line when the yellow starts stays
# there (``yellow_standing_stop``, 05/12/2026, off by default): below this
# speed [m/s] it has no approach to judge. The Chauhan et al. (2022) logit is
# fitted on vehicles that approach the line; a driver waiting at the line does
# not start on yellow. It is off by default: in the behavioural mode a rider or
# a U-turner who waits at the line during green and clears when the opposing
# flow stops at the yellow is observed behaviour (seed 1: 4,458 -> 4,325
# vehicles passed, 59 -> 34 U-turns done on the SE arm), and the real hole is
# narrower (``yellow_go_lapse``, next).
YELLOW_STANDING_SPEED = 0.5
# A "go" taken in the yellow lapses when the opposing green starts
# (``yellow_go_lapse``, 05/12/2026, on by default). ``_green_for`` always said
# so, but a vehicle whose centre was past its stop point counted as committed
# (``position > stop point``), kept its entry token (the stale-token rule voids
# only tokens of vehicles before the stop point) and entered the junction in
# the other arm's green. Car #215 of the observer (seed 1) crept 0.84 m past
# its stop point on its own green (U-turn creep, 0.73 m of its nose still before
# the line), was held by the negotiator for the whole yellow (minor_wait), got
# "go" because it was past the stop point, and crossed its line at tick 1808,
# 7 ticks into the LVL green. At the first tick of the opposing green a vehicle
# with a "go" that has not entered the junction, that is past its stop point and
# can still stop before the line (``_stop_decel_limit``) loses its token and
# its stop point moves to where it stops (comfortable deceleration, at most the
# room to the line).
# Green countdown (``countdown=True``, fixed plan only: under the RL policy
# the end of green is not known in advance). In the last seconds of a green
# countdown a driver who would not be over the line in time starts braking:
# binary logit of crossing, Chiou & Chang (2010), Accident Analysis &
# Prevention 42, 1057-1065, Table 3, with the green signal countdown display
# (Hsinchu, Taiwan, scooter-dominated mixed traffic, n = 3,803):
# U = 0.5908 + 0.5436 T[s] - 0.0906 D[m] + 0.0718 V[km/h], T the green
# seconds left on the display. Applied over the green stages G7..G1 the model
# was estimated on, as a latent threshold: one uniform draw per vehicle and
# green; it stops as soon as P(cross) falls below it.
CHIOU2010_GSCD = {"constant": 0.5908, "T": 0.5436, "D": -0.0906, "V": 0.0718}
COUNTDOWN_WINDOW = 7.0

# Vehicle types. The index is the type code of the demand file (third
# column): 0 motorbike, 1 car, 2 heavy vehicle.
VEHICLE_KINDS = ("motorbike", "car", "heavy")

# Parameters per vehicle type: car following (IDM: a, b, s0, T), body size
# (m) and desired speed (km/h, normal distribution). The car and motorbike
# values are the model's original engineering values, not calibrated;
# override any of them with ``vehicle_params`` (see calibration.py).
#
# "heavy" merges trucks and buses/coaches into one class. Neither GAMA nor
# SUMO has such a merged class, so the values combine their defaults:
#   length, width, accel: SUMO vClass defaults (SUMOVehicleClass.cpp
#     getDefaultVehicleLength, SUMOVTypeParameter.cpp VClassDefaultValues /
#     getDefaultAccel) for "truck" (7.1 m, 2.4 m, 1.3 m/s^2) and "bus"
#     (12 m, 2.5 m, 1.2 m/s^2), weighted 59:41 like small_truck_bus :
#     heavy_truck_bus in the Nguyen Trai - Khuat Duy Tien counts
#     (train/benchmarks/gama/data/traffic_data_NT_KDT.csv).
#   decel: SUMO getDefaultDecel gives trucks/buses 4.0 against 4.5 for
#     passenger cars; the same ratio applied to this model's car value.
#   gap: SUMO minGap is the same (2.5 m) for cars, trucks and buses, so the
#     model's car value is kept.
#   headway: default ``time_headway`` of GAMA's driving skill (1.5 s,
#     DrivingSkill.java). SUMO uses one tau for every class; heavy vehicles
#     keeping more headway than cars is the modelling choice here.
#   speed: SUMO speedFactor has mean 1 for every class and deviation 0.05
#     for trucks against 0.1 for cars: the car mean with half its spread.
#   axles: the body is the AASHTO single-unit truck design vehicle SU (Green
#     Book, metric: 9.2 x 2.4 m, front overhang 1.2 m, rear overhang 1.8 m,
#     wheelbase 6.1 m). With the 9.0 m length kept: front overhang 1.2 m,
#     rear overhang 1.7 m, wheelbase 6.1 m.
#   min_turn_radius: AASHTO SU-30 minimum centreline turning radius (front
#     axle centre at steering lock), 38 ft = 11.6 m.
#   lat_accel: lateral acceleration in curves; urban bus passengers rate
#     1.5 m/s^2 "uncomfortable" (Nguyen et al., Singapore). Light vehicles
#     use the simulator-wide ``curve_lat_accel``.
# The width fixes the number of sublanes a type occupies (GAMA
# ``num_lanes_occupied``): ceil(width / SUBLANE_WIDTH) = 1, 3 and 4.
#   car min_turn_radius (06/12/2026, U-turns only): none. The model car is
#     4.5 x 1.7 m, shorter than AASHTO design vehicle P (5.79 x 2.13 m,
#     6.4 m CTR); no wheelbase or steering lock is set for it, so a minimum
#     radius would be an invented number. The U-turn exit is chosen from the
#     central lane pool instead (``_uturn_options``), and the connector's
#     measured curvature still caps the speed (``_curve_speed_cap``).
#     Motorbikes have none either: an assumption (no source yet).
DEFAULT_VEHICLE_PARAMS = {
    "car": {"accel": 2.5, "decel": 3.0, "gap": 1.0, "headway": 1.2,
            "length": 4.5, "width": 1.7, "speed_mean": 50.0, "speed_sd": 5.0},
    "motorbike": {"accel": 2.0, "decel": 3.0, "gap": 0.3, "headway": 0.6,
                  "length": 1.9, "width": 0.7, "speed_mean": 40.0, "speed_sd": 5.0},
    "heavy": {"accel": 1.25, "decel": 2.7, "gap": 1.0, "headway": 1.5,
              "length": 9.0, "width": 2.45, "speed_mean": 50.0, "speed_sd": 2.5,
              "front_overhang": 1.2, "rear_overhang": 1.7,
              "min_turn_radius": 11.6, "lat_accel": 1.5},
}
# Share of heavy vehicles in the generated demand. With the model's 85 %
# motorbikes, the remaining 15 % split like car : (truck + bus) in the same
# counts (22.5 % : 4.9 %) gives 2.7 %. The counts are from another junction:
# an assumption for Le Van Luong - Hoang Dao Thuy, to be replaced by counts.
# 01/12/2026: halved to 1.5 % (mostly buses; trucks are restricted in the
# inner city by day), at the user's request. Saved configurations that name
# a share keep it.
DEFAULT_HEAVY_RATIO = 0.015
# Share of vehicles that U-turn at the junction (29/11/2026), taken from the
# through share. One third of the left-turn share (30/11/2026): left 0.20,
# right 0.20, U-turn 0.067, through 0.533. No count
# exists for this junction: a placeholder until one is made. Safe mode only;
# the GAMA model has no U-turns.
DEFAULT_UTURN_RATIO = 0.2 / 3
# Body widths (m) by number of occupied sublanes, used where only a lane
# movement id ("<connector>@<lane>:<occupied>") is known.
HALF_WIDTH_BY_OCCUPIED = {
    math.ceil(values["width"] / SUBLANE_WIDTH - 1e-9): values["width"] / 2.0
    for values in DEFAULT_VEHICLE_PARAMS.values()
}
# Reference length of the longest light vehicle. Distance windows that were
# tuned for it grow by the excess length of longer vehicles.
LIGHT_VEHICLE_LENGTH = 4.5


def vehicle_kind(value):
    """Normalise a vehicle type given as name, demand code or car flag."""
    if isinstance(value, str):
        if value in VEHICLE_KINDS:
            return value
    elif isinstance(value, bool):
        return "car" if value else "motorbike"
    elif isinstance(value, int) and 0 <= value < len(VEHICLE_KINDS):
        return VEHICLE_KINDS[value]
    raise ValueError(f"unknown vehicle type {value!r}")


def kind_from_draw(draw, motorbike_ratio, heavy_ratio):
    """Vehicle type from one uniform draw.

    Heavy vehicles take the low end of the interval that used to be cars, so
    ``heavy_ratio = 0`` reproduces the two-type demand draw for draw.
    """
    if draw < heavy_ratio:
        return "heavy"
    return "car" if draw < 1.0 - motorbike_ratio else "motorbike"


def occupied_sublanes(width):
    return max(1, math.ceil(width / SUBLANE_WIDTH - 1e-9))

# Lateral movement. A sublane change lasts sqrt(6 W / a_allow) (Naseri et al.
# 2017) times this factor; the second table is the duration (s) a vehicle
# starts with. Motorbikes move sideways faster than cars. Heavy vehicles are
# slower: an assumption, neither GAMA nor SUMO sets this per vehicle class.
LATERAL_DURATION_FACTOR = {"motorbike": 0.6, "car": 1.0, "heavy": 1.3}
LATERAL_DURATION = {"motorbike": 0.6, "car": 1.2, "heavy": 1.6}

# Candidate-window safety margin (m) around indexed progress.
INDEX_MARGIN = 0.5


def traffic_sublanes(road, kind):
    """Usable curb-first sublanes: motorcycles may use the BRT strip."""
    if kind == "motorbike":
        return road.get("motorbike_num_lanes",
                        road.get("physical_num_lanes", road["num_lanes"]))
    return road["num_lanes"]


def road_lengths(path=ROOT / "includes" / "roads.geojson"):
    source = json.loads(Path(path).read_text(encoding="utf-8"))
    roads = {}
    for feature in source["features"]:
        props = feature["properties"]
        points = feature["geometry"]["coordinates"]
        length = sum(math.dist(a[:2], b[:2]) for a, b in zip(points, points[1:]))
        road = roads[props["id"]] = {**props, "length": length}
        reserved = props.get("brt_sublanes", 0)
        if reserved:
            if (type(reserved) is not int or not 0 < reserved < road["num_lanes"]
                    or road.get("kind") not in ("approach", "exit")):
                raise ValueError(f"Invalid BRT reservation on {props['id']}")
            # Lane zero is curb-side. The physical geometry still uses the
            # original width; cars and heavy vehicles use only the prefix of
            # the sublane indices. Motorcycles can use the whole width.
            road["physical_num_lanes"] = road["num_lanes"]
            road["num_lanes"] -= reserved
    return roads


def _brt_exit_sublanes(connector, outgoing, regular_lanes):
    """Full connector cells whose merge footprints fit the mixed-traffic exit."""
    edge = (outgoing.num_lanes - 0.5) * SUBLANE_WIDTH
    origin = outgoing.pose(0.0, edge)
    nx, ny = origin.ty, -origin.tx

    def exit_shift(shift):
        point = connector.pose(connector.length, shift)
        return edge - (point.x - origin.x) * nx - (point.y - origin.y) * ny

    zero = exit_shift(0.0)
    slope = (exit_shift(SUBLANE_WIDTH) - zero) / SUBLANE_WIDTH
    if slope <= 0.0:
        raise ValueError("Invalid BRT merge alignment")
    limit = (regular_lanes - 0.5) * SUBLANE_WIDTH
    return min(connector.num_lanes,
               math.floor((limit - zero) / slope / SUBLANE_WIDTH + 0.5 + 1e-6))


def _brt_regular_feeder_sublanes(connector_id, connector, outgoing, regular_lanes):
    count = _brt_exit_sublanes(connector, outgoing, regular_lanes)
    return count - int(connector_id in BRT_LEFT_BODY_CLEARANCE)


def smooth_connector_lines(source, step=1.0, lead=0.1):
    """Copy of a road layout with smooth left-turn and through connectors.

    The layout samples these connectors at 13 points and then moves the second
    and the last but one so that the first and the last segment follow the
    approach and the exit. Where approach and exit are not parallel (8 deg
    between NW and SE), the whole correction falls on one 4.4 m segment: the
    path zigzags by 10-17 deg beside the stop line. Two riders abreast there
    (0.10 m between their bodies) touched with their corners, and the body
    guard stopped one of them from 6 m/s within one step (22/12/2026: most of
    the speed drops above the emergency deceleration that were left).

    Each line is replaced by the cubic Bezier curve between the same end points
    that is tangent to the approach and to the exit, sampled every ``step`` m
    and with ``lead`` m of straight line at both ends. For a left turn the
    handles are 2/3 of the way to the intersection of the two tangents, which
    is the quadratic Bezier curve of the layout itself; for a through
    connector (nearly parallel tangents) they are a third of its length.
    """
    from copy import deepcopy
    out = deepcopy(source)
    features = {f["properties"]["id"]: f for f in out["features"]}

    def direction(feature, first):
        points = feature["geometry"]["coordinates"]
        a, b = (points[0], points[1]) if first else (points[-2], points[-1])
        d = math.dist(a[:2], b[:2])
        return (b[0] - a[0]) / d, (b[1] - a[1]) / d

    for feature in out["features"]:
        props = feature["properties"]
        if props.get("kind") != "connector" or props.get("turn") not in ("left", "through"):
            continue
        approach = features.get(f"{props['arm']}_in")
        exit_road = features.get(f"{props['to_arm']}_out")
        if approach is None or exit_road is None:
            continue
        points = feature["geometry"]["coordinates"]
        p0, p1 = tuple(map(float, points[0][:2])), tuple(map(float, points[-1][:2]))
        u0, u1 = direction(approach, False), direction(exit_road, True)
        chord = (p1[0] - p0[0], p1[1] - p0[1])
        span = math.hypot(*chord)
        if span < 10.0 * lead:
            continue
        handle0 = handle1 = span / 3.0
        cross = u0[0] * u1[1] - u0[1] * u1[0]
        if abs(cross) >= 0.2:
            # p0 + a u0 = p1 - b u1
            a = (chord[0] * u1[1] - chord[1] * u1[0]) / cross
            b = (u0[0] * chord[1] - u0[1] * chord[0]) / cross
            if a > 0.0 and b > 0.0:
                handle0, handle1 = 2.0 * a / 3.0, 2.0 * b / 3.0
        c0 = (p0[0] + handle0 * u0[0], p0[1] + handle0 * u0[1])
        c1 = (p1[0] - handle1 * u1[0], p1[1] - handle1 * u1[1])

        def curve(t):
            w = 1.0 - t
            k0, k1, k2, k3 = w * w * w, 3.0 * w * w * t, 3.0 * w * t * t, t * t * t
            return (k0 * p0[0] + k1 * c0[0] + k2 * c1[0] + k3 * p1[0],
                    k0 * p0[1] + k1 * c0[1] + k2 * c1[1] + k3 * p1[1])

        # Points at equal arc length of a fine sampling.
        fine = [curve(i / 2000.0) for i in range(2001)]
        arc = [0.0]
        for a, b in zip(fine, fine[1:]):
            arc.append(arc[-1] + math.dist(a, b))
        count = max(2, int(round(arc[-1] / step)))
        line = [p0, (p0[0] + lead * u0[0], p0[1] + lead * u0[1])]
        j = 0
        for i in range(1, count):
            target = arc[-1] * i / count
            while arc[j + 1] < target:
                j += 1
            f = (target - arc[j]) / (arc[j + 1] - arc[j])
            line.append((fine[j][0] + f * (fine[j + 1][0] - fine[j][0]),
                         fine[j][1] + f * (fine[j + 1][1] - fine[j][1])))
        line += [(p1[0] - lead * u1[0], p1[1] - lead * u1[1]), p1]
        feature["geometry"]["coordinates"] = [[x, y] for x, y in line]
    return out


def align_connector_starts(source, smooth=False):
    """Copy of a road layout whose connectors start under their corridor.

    Connectors are drawn median-aligned with the approach and the exit. On
    an approach wider than its exit the turn corridor can then start partly
    outside the connector: the through corridor of the NW approach (11
    sublanes, through sublanes 2-7) maps to -1.05 ... 4.2 m on NW_SE (8
    sublanes), so its curb sublane had no counterpart in the junction or on
    the SE exit, and riders there crossed the junction and entered the exit
    over its curb (01/12/2026 audit). Such a connector is skewed: its start
    moves sideways by the overhang, tapering to nothing at the exit, so the
    corridor's sublane paths run straight into the exit sublanes. ``smooth``:
    the taper starts and ends flat, so that the end tangents stay those of the
    approach and the exit.
    """
    from copy import deepcopy
    features = {f["properties"]["id"]: f for f in source["features"]}
    out = deepcopy(source)
    out_features = {f["properties"]["id"]: f for f in out["features"]}
    for road_id, feature in features.items():
        props = feature["properties"]
        if props.get("kind") != "connector" or props.get("turn") == "right":
            continue
        approach = features.get(f"{props['arm']}_in")
        if approach is None:
            continue
        lanes_in = int(approach["properties"]["num_lanes"])
        lanes = int(props["num_lanes"])
        # U-turns have dedicated, already located traces. Their physical
        # curve offsets must not be skewed when the public corridor shrinks.
        reserved = approach["properties"].get("brt_sublanes", 0)
        usable = lanes_in - reserved if props.get("turn") != "uturn" else lanes_in
        first, last = turn_lane_bounds(usable, 1, props["turn"])
        old = GeometryRoad(approach["geometry"]["coordinates"], lanes_in)
        new = GeometryRoad(feature["geometry"]["coordinates"], lanes)
        exit_feature = features.get(f"{props['to_arm']}_out")
        exit_props = exit_feature["properties"] if exit_feature else {}
        exit_reserve = exit_props.get("brt_sublanes", 0)
        # The left/through approach should align with the reduced connector
        # corridor, not with the cells that would merge into a BRT lane.
        capacity = lanes
        if exit_reserve and props["turn"] != "uturn":
            exit_geom = GeometryRoad(exit_feature["geometry"]["coordinates"],
                                     exit_props["num_lanes"])
            capacity = _brt_regular_feeder_sublanes(
                road_id, new, exit_geom, exit_geom.num_lanes - exit_reserve)
        origin = new.pose(0.0, (lanes - 0.5) * SUBLANE_WIDTH)
        nx, ny = origin.ty, -origin.tx

        def seam_shift(shift):
            point = old.pose(old.length, shift)
            offset = (point.x - origin.x) * nx + (point.y - origin.y) * ny
            return (lanes - 0.5) * SUBLANE_WIDTH - offset

        low = seam_shift(first * SUBLANE_WIDTH)
        high = seam_shift(last * SUBLANE_WIDTH)
        skew = 0.0
        if low < -0.05:
            skew = -low            # positive: the start moves to the right
        elif high > (capacity - 1) * SUBLANE_WIDTH + 0.05:
            skew = (capacity - 1) * SUBLANE_WIDTH - high
        if abs(skew) < 1e-9 or high + skew > (capacity - 1) * SUBLANE_WIDTH + 0.05 \
                or low + skew < -0.05:
            continue
        points = [tuple(map(float, p[:2])) for p in feature["geometry"]["coordinates"]]
        total = new.length
        moved = []
        for index, point in enumerate(points):
            tx, ty = new.vertex_tangents[index][0 if index else 1]
            if 0 < index < len(points) - 1:
                ax, ay = new.vertex_tangents[index][0]
                bx, by = new.vertex_tangents[index][1]
                tx, ty = ax + bx, ay + by
                norm = math.hypot(tx, ty) or 1.0
                tx, ty = tx / norm, ty / norm
            if exit_reserve and props["turn"] != "uturn":
                # Keep the end and its tangent unchanged so the projected
                # connector reservation also remains unchanged after alignment.
                end = total - min(5.0, 0.25 * total)
                u = min(1.0, new.cumulative[index] / end)
                weight = skew * (1.0 - u * u * (3.0 - 2.0 * u))
            elif smooth:
                u = new.cumulative[index] / total
                weight = skew * (1.0 - u * u * (3.0 - 2.0 * u))
            else:
                weight = skew * (1.0 - new.cumulative[index] / total)
            # Right normal (ty, -tx), as in ``Road.pose``.
            moved.append([point[0] + ty * weight, point[1] - tx * weight])
        out_features[road_id]["geometry"]["coordinates"] = moved
    return out


try:
    import cython
except ImportError:
    if __package__:
        from ._native import cython
    else:
        from _native import cython

if cython.compiled:
    from dataclasses import dataclass as vehicle_dataclass
else:
    from dataclasses import dataclass
    vehicle_dataclass = dataclass(slots=True)


@vehicle_dataclass
class Vehicle:
    arm: str
    to_arm: str
    maneuver: str
    lane: int
    occupied: int
    length: float
    desired: float
    accel: float
    decel: float
    gap: float
    headway: float
    approach_end: float
    connector_end: float
    route_end: float
    demand_row_id: int = -1
    position: float = 0.0
    speed: float = 0.0
    time_since_lane_change: float = 0.0
    leading_distance: float = math.inf
    leading_speed: float = 0.0
    road: str = ""
    creation_id: int = -1
    created_cycle: int = 0
    current_lateral_shift: float = 0.0
    start_lateral_shift: float = 0.0
    target_lateral_shift: float = 0.0
    lane_change_progress: float = 1.0
    lateral_duration: float = 0.8
    lane_change_from: int = -1
    gama_entered: bool = True
    seam_from_road: str = ""
    seam_to_road: str = ""
    seam_progress: float = 0.0
    seam_shift: float = 0.0
    junction_wait_since: float | None = None
    junction_entry_token: bool = False
    token_stall_time: float = 0.0
    token_cooldown_until: float = -1.0
    merge_wait: float = 0.0
    # Stop-or-go decision for the yellow interval ``yellow_epoch``.
    yellow_go: bool = False
    yellow_epoch: int = -1
    # Green countdown: chose to stop before the yellow of epoch + 1.
    countdown_stop_epoch: int = -1
    # Lateral shift of the corridor sublane an impatient merger is claiming;
    # followers in that sublane yield to it (courtesy gap). NaN = no claim.
    merge_claim_shift: float = math.nan
    queue_stop_offset: float = 0.0
    # Seconds standing still on the connector (jam safety net).
    junction_standstill: float = 0.0
    # Lateral evasive manoeuvre in the junction (cut tail / run in front):
    # until it completes, the junction negotiation treats the vehicle as
    # already in its target band.
    evading: bool = False
    # Vehicle type ("motorbike", "car", "heavy") and half body width (m).
    # Left empty they follow from the number of occupied sublanes.
    kind: str = ""
    half_width: float = 0.0
    # Sideways reach (m) of the body beyond its path band where the path
    # bends under a long rigid body (see ``_update_body_sweep``).
    body_sweep: float = 0.0
    # Two-axle rigid body (heavy vehicles; 0 = body tangent to its path at
    # its centre). The front axle follows the sublane path, the rear axle
    # trails it (tractrix): see ``_axles``.
    wheelbase: float = 0.0
    front_overhang: float = 0.0
    leading_heavy: bool = False
    leading_from: tuple = ("", 0.0)
    rear_axle: tuple | None = None
    front_axle_s: float = math.nan
    # Lateral acceleration allowed in curves (m/s^2); 0 = simulator value.
    lat_accel: float = 0.0
    # Safe-mode oblique following on an approach; base is the lane centre to
    # restore when the predicted lateral opening closes.
    dynamic_lateral: bool = False
    # U-turn exit lane drawn at creation (30/11/2026): exit sublane e counted
    # from the median and connector offset k; -1 when not a U-turn.
    uturn_exit: int = -1
    uturn_k: int = -1
    # Wanted exit sublane e* (the one drawn at creation). ``uturn_exit`` is the
    # exit sublane of the connector the vehicle is currently set to drive: they
    # differ once ``uturn_retarget`` moved it to a nearer option (04/12/2026);
    # on the exit road it then steers back towards ``uturn_want`` (phase 3).
    uturn_want: int = -1
    gap_path: object = None

    in_road: str = ""
    conn_road: str = ""
    out_road: str = ""

    def __reduce_ex__(self, protocol):
        state = {field.name: getattr(self, field.name) for field in fields(self)}
        return __newobj__, (type(self),), (None, state)

    def __setstate__(self, state):
        for name, value in state[1].items():
            setattr(self, name, value)
        if "gap_path" not in state[1]:
            self.gap_path = None
        if "dynamic_lateral" not in state[1]:
            self.dynamic_lateral = False
        if "uturn_k" not in state[1]:
            self.uturn_exit = self.uturn_k = -1
        if "uturn_want" not in state[1]:
            self.uturn_want = self.uturn_exit

    def __post_init__(self):
        self.in_road = f"{self.arm}_in"
        self.conn_road = (uturn_connector_id(self.arm, self.uturn_k) if self.maneuver == "uturn"
                          else f"{self.arm}_{self.to_arm}")
        self.out_road = f"{self.to_arm}_out"
        if self.uturn_want < 0:
            self.uturn_want = self.uturn_exit
        if not self.kind:
            self.kind = VEHICLE_KINDS[min(self.occupied, len(VEHICLE_KINDS)) - 1]
        if self.half_width <= 0.0:
            self.half_width = HALF_WIDTH_BY_OCCUPIED.get(
                self.occupied, self.occupied * SUBLANE_WIDTH / 2.0 - 0.2)

    def lane_change_duration(self, lateral_distance):
        # Cubic Bezier with a 2 m/s² lateral acceleration allowance.
        return max(0.4, math.sqrt(3.0 * max(0.4, lateral_distance)) *
                   LATERAL_DURATION_FACTOR[self.kind])

    def bezier_control_points(self) -> tuple[tuple[float, float], tuple[float, float], tuple[float, float], tuple[float, float]]:
        """Return (P1, P2, P3, P4) cubic Bezier control points per Naseri et al. (2017) Section 3.1."""
        speed = max(1.0, self.speed)
        length = speed * max(0.1, self.lateral_duration)
        p1 = (0.0, self.start_lateral_shift)
        p2 = (length / 3.0, self.start_lateral_shift)
        p3 = (2.0 * length / 3.0, self.target_lateral_shift)
        p4 = (length, self.target_lateral_shift)
        return p1, p2, p3, p4

    def bezier_curvature_radius(self) -> float:
        """Minimum curvature radius r = v^2 / a_allow per Naseri et al. (2017) Section 3.1."""
        speed = max(1.0, self.speed)
        a_allow = 2.0  # Comfort acceleration limit (Wu et al. 2009, Naseri et al. 2017)
        return speed * speed / a_allow


def _vehicle_road_state(vehicle):
    road = vehicle.road
    in_road, conn_road = vehicle.in_road, vehicle.conn_road
    if road:
        if road == in_road and vehicle.position > vehicle.approach_end:
            road = vehicle.road = conn_road
        elif road == conn_road and vehicle.position > vehicle.connector_end:
            road = vehicle.road = vehicle.out_road
    if not road:
        if vehicle.position <= vehicle.approach_end:
            road = vehicle.road = in_road
        elif vehicle.position <= vehicle.connector_end:
            road = vehicle.road = conn_road
        else:
            road = vehicle.road = vehicle.out_road
    if road == in_road:
        return road, vehicle.position
    if road == conn_road:
        return road, vehicle.position - vehicle.approach_end
    return road, vehicle.position - vehicle.connector_end


# Optional per-type parameters (absent = no limit of the type's own).
OPTIONAL_VEHICLE_PARAMS = {"lat_accel", "min_turn_radius"}

# Behaviour settings of the simulator that may be passed as ``behavior={...}``:
# name -> accepted type(s). They are documented at the class attributes.
INNER_SWEEP = 1.1        # m by which the rear of a heavy vehicle cuts into a left turn
BEHAVIOR_FIELDS = {
    "standstill_clearance": (int, float), "consistent_jam_gap": bool,
    "feasible_braking": bool, "smooth_connectors": bool, "gap_seek_range": (int, float),
    "gap_seek_reach": int, "seek_standing_margin": (int, float),
    "approach_scan_reach": int, "moto_lc_cooldown": (int, float),
    "spawn_least_queue": bool, "car_through_wide": bool,
    "clearing_speed": (int, float), "left_car_inward": bool,
    "exit_spread": bool, "exit_spread_reach": (int, float), "cars_in_lanes": bool, "uturn_inner_lane": bool,
    "exit_spread_arms": (list, tuple), "brt_through_keep_out": bool,
    "brt_through_open": bool, "kerb_on_green": bool, "left_cars_inner": bool,
    "car_corner_reach": bool, "yawed_car_reach": bool, "side_check_at_line": bool,
    "inner_rider_check": bool, "driver_box_speed": bool, "left_corridor_lanes": dict, "riders_share_left_lanes": bool, "look_ahead_bodies": bool,
}


def check_behavior(behavior):
    """Validated copy of a ``behavior`` mapping (see ``BEHAVIOR_FIELDS``)."""
    result = {}
    for name, value in (behavior or {}).items():
        kind = BEHAVIOR_FIELDS.get(name)
        if kind is None:
            raise ValueError(f"unknown behavior setting {name!r}")
        if not isinstance(value, kind) or (kind is not bool and isinstance(value, bool)):
            raise ValueError(f"behavior setting {name!r} has the wrong type")
        if kind is dict:
            if (not set(value) <= set(ARMS) or
                    any(type(n) is not int or not 1 <= n <= 3 for n in value.values())):
                raise ValueError(f"behavior setting {name!r}: arms and 1 to 3 lanes expected")
            result[name] = dict(value)
            continue
        if kind == (list, tuple):
            value = tuple(value)
            if not set(value) <= set(ARMS):
                raise ValueError(f"behavior setting {name!r}: unknown arm")
        elif kind is not bool and not math.isfinite(value):
            raise ValueError(f"behavior setting {name!r} must be finite")
        result[name] = value
    return result


class LeVanLuongSimulator:
    """Le Van Luong simulation with safe (default) or GAMA 2025.6.4 mode."""
    # Existing pickled workers predate the behavior switches and bypass __init__.
    queue_anticipation = False
    dynamic_filtering = False
    reactive_startup = False
    gap_seek = False
    gap_seek_moves = 0
    quick_lateral = False
    heading_cone = False
    # Curve kinematics fixes (04/12/2026): pickled workers predate the switch.
    curve_kinematics_fix = False
    moto_shuffle_standing_only = False
    # U-turn retargeting (04/12/2026): pickled workers predate the switch.
    uturn_retarget = False
    # Creeping U-turners that claim the lane (05/12/2026): pickled workers
    # predate the switch; ``_creep_caps`` maps a creation id to its speed cap.
    uturn_creep_claim = False
    # Standing vehicles do not go on yellow (05/12/2026): pickled workers
    # predate the switch.
    yellow_standing_stop = False
    # A yellow "go" lapses at the opposing green (05/12/2026): pickled workers
    # predate the switch.
    yellow_go_lapse = False
    # Round 8 (07/12/2026): pickled workers predate the two switches.
    apart_symmetric = False
    diverge_ring_release = False
    # Round 9 (07/12/2026): pickled workers predate the two switches.
    blocked_holder = False
    inside_commit = False
    _creep_caps = {}
    _uturn_ladders = {}
    _uturn_lookup = {}
    signal_plan = "two_phase"
    _split_timing = DEFAULT_SPLIT_HDT_TIMING
    junction_speed = 40.0 / 3.6
    junction_speed_hdt = None
    # Left-turning cars from a BRT approach move to the median side in the box.
    left_car_inward = True
    # Through motorbikes keep out of the cars' left lane on a BRT approach.
    brt_through_keep_out = False
    # Minimum bumper gap (m) kept behind a body on approaches and exits; it
    # was a fixed 1.0 m. Motorbike queues pack tighter (calibrated).
    standstill_clearance = 1.0
    # One jam distance (22/12/2026). On approaches and exits the movement guard
    # keeps ``max(standstill_clearance, both gaps)`` behind a body, while the
    # car-following law aimed at the vehicle's own ``gap`` (0.3 m for a
    # motorbike): riders rolled up to the queue at 2 m/s and were stopped by
    # the guard in one step (98 % of the speed drops above the emergency
    # deceleration). True: the car-following law uses the guard's distance.
    consistent_jam_gap = True
    # No constraint of the movement pass may ask for more than ``max_decel``
    # (22/12/2026): a vehicle that cannot respect a gap, a stop point or a
    # yield point any more brakes with the emergency deceleration and passes
    # it; only the body guards, which prevent contact, may still stop it
    # harder. ``infeasible_stops`` counts those vehicle steps.
    feasible_braking = True
    infeasible_stops = 0
    # Speed drops above the emergency deceleration made by the body guards, which
    # keep bodies from touching whatever it takes (vehicle steps).
    guard_hard_stops = 0
    look_ahead_caps = 0
    _box_bodies = ()
    # Vehicles whose front crossed the stop line while their movement was red,
    # right turners (who may, with caution) excluded. ``entries_during_red``
    # counts centres: a vehicle whose front crossed on yellow is in it too.
    front_entries_on_red = 0
    # On right-turn and U-turn connectors the gap to the body ahead is measured
    # between the bodies, along the path (22/12/2026). On a radius of 5 m the
    # corners of a car stand 0.4 m out of its sublanes and two riders cannot
    # ride abreast 0.8 m apart; the difference of progress saw neither.
    body_gap_turns = ("right", "uturn")
    # A vehicle rolling faster than ``LOOK_SPEED`` brakes in time for a body that
    # stands in its way in or near the box, whatever road or sublane that body is
    # on (22/12/2026). Lanes, conflict zones and queues do not cover every case:
    # the nose of a car waiting in a U-turn, the corner of a car on a tight right
    # turn, a right turner standing half in the kerb sublane. The body guard then
    # stopped riders from up to 10 m/s within one step.
    look_ahead_bodies = True
    LOOK_SPEED = 1.0
    # Two cars that start abreast into a curve lie in each other's path for as long as
    # one of them rolls a little slower. Each took the other for a body in its way in
    # turn, and both crept through the whole left turn at 1 m/s (23/12/2026). Among
    # vehicles that roll faster than this, only the one further back brakes.
    ROLL_SPEED = 0.1
    LOOK_PAST_SPEED = 3.0      # m/s, on an approach (``_look_past_leader``)
    # Left-turn and through connectors follow smooth curves tangent to the
    # approach and the exit instead of the 13-point lines of the layout
    # (22/12/2026, see ``smooth_connector_lines``).
    smooth_connectors = True
    # Lateral filtering of riders on the approach (21/12/2026). Defaults keep
    # the earlier behaviour. ``gap_seek_range``: how far before the line a
    # slow rider looks for a freer sublane (was GAP_SEEK_RANGE);
    # ``gap_seek_reach``: how many sublanes either side it looks (was 2);
    # ``seek_standing_margin`` >= 0: longitudinal margin to a standing car
    # or truck it slides past while both stand (else 1.5 m);
    # ``approach_scan_reach``: sublanes either side a moving through rider
    # considers for a discretionary change (was 1); ``moto_lc_cooldown``:
    # seconds between its discretionary changes (was 4.0);
    # ``spawn_least_queue``: a new vehicle enters at the sublane of its
    # corridor with the shortest queue at the boundary.
    gap_seek_range = GAP_SEEK_RANGE
    gap_seek_reach = 2
    seek_standing_margin = -1.0
    approach_scan_reach = 1
    moto_lc_cooldown = 4.0
    spawn_least_queue = False
    # Through cars and trucks on an approach with a BRT lane may also use
    # the innermost mixed lane (shared with the cars turning left), not
    # only the middle lane (21/12/2026). 3 mixed lanes: kerb lane for the
    # right turns, middle and inner lanes for through traffic.
    car_through_wide = False
    # A vehicle still in the box after its movement has turned red hurries
    # to clear it (21/12/2026): its box speed limit rises to this value
    # (m/s) on straight stretches; 0 keeps the ordinary limit.
    clearing_speed = 0.0
    # Through vehicles spread over the whole width of their exit (22/12/2026):
    # on the first ``exit_spread_reach`` of the connector a through car or
    # motorbike steers, one sublane at a time and only where the move
    # touches no body, towards the exit sublane with the most time to the
    # vehicles that will reach it (turners merging from other connectors,
    # vehicles already on the exit), the inner sublanes included. Without it
    # the connector keeps the approach sublane, and the riders going straight
    # on from NW never reached the four innermost sublanes of the SE exit.
    exit_spread = True
    exit_spread_reach = 0.7
    # Arms it applies to. All four arms cost capacity on Le Van Luong (4 seeds,
    # 22/12/2026: NE -13 % -> -19 %), whose riders already use most of the exit.
    exit_spread_arms = ("NW",)
    exit_spread_moves = 0
    # Through motorbikes may also ride in the BRT lane on a BRT approach.
    brt_through_open = False
    # Through motorbikes may move into the kerb-side sublanes of the right corridor
    # while their signal is green and no right turner is near (22/12/2026): the
    # queue discharges over the whole width. At red these sublanes stay free for the
    # right turners, who may go then. Only where the sublane has a counterpart on
    # the through connector and on the exit (both Le Van Luong approaches; the
    # exits of Hoang Dao Thuy are narrower than its approaches).
    kerb_on_green = True
    KERB_CLEAR = 12.0      # m before and behind the rider without a right turner
    # On an approach with a BRT lane, cars turning left keep to the inner edge of the
    # innermost mixed lane, as drivers do before a left turn (22/12/2026). One
    # sublane off it, a through rider passed on its left at 11 m/s and the car
    # turned across the rider's path.
    left_cars_inner = True
    # Through cars and heavy vehicles queue in marked lanes of ``LANE_SUBLANES`` sublanes,
    # counted from the median, each at the inner side of its lane, and change from lane to
    # lane (22/12/2026). Placed on any sublane they straddled two lanes and closed both.
    cars_in_lanes = False
    # Beside a BRT lane, cars make their U-turn from and into the mixed lane next to it
    # (22/12/2026). ``UTURN_CAR_MIN_START`` and ``uturn_car_exit_pool`` count from the edge
    # of the mixed lanes: the car queued across two lanes, held the through traffic of
    # both, and left across two lanes. Other arms keep these positions.
    uturn_inner_lane = False
    # Lanes (3.2 m) of the left-turn corridor of an approach, by arm; one where
    # nothing is given. The through corridor keeps what is left of it. A site fact:
    # two lanes are needed where nearly half of the arm turns left (NW).
    left_corridor_lanes = {}
    # Riders going straight on may queue in the outer ones of several left-turn
    # lanes too, among the left turners (22/12/2026): both movements get green
    # together, and from there the riders reach the inner half of the exit.
    # False: they keep to the lanes outside the left-turn lanes, like cars.
    riders_share_left_lanes = True
    left_inward_moves = 0

    def __setstate__(self, state):
        self.__dict__.update(state)
        if "four_wheel_gap" not in state:
            self.four_wheel_gap = GapSeeking()
        self.__dict__.setdefault("signal_plan", "two_phase")
        self.__dict__.setdefault("_split_timing", DEFAULT_SPLIT_HDT_TIMING)
        self.__dict__.setdefault("junction_speed", 40.0 / 3.6)
        self.__dict__.setdefault("junction_speed_hdt", None)

    def _dynamic_lateral_target(self, vehicle, road, progress):
        """Return a collision-free partial offset in the existing turn corridor.

        The road index bounds the local lookup. Candidate offsets are checked
        against predicted relative motion over one lateral transition, so a
        rear vehicle closing into the opening and a blocked forward outlet both
        veto the move. Returning the lane centre pulls a rider back when the
        provisional gap closes.
        """
        base = vehicle.lane * SUBLANE_WIDTH
        current = vehicle.current_lateral_shift
        nearby = self._nearby(road, progress - 20.0, progress + 35.0)
        left = right = None
        for other in nearby:
            if other is vehicle or other.road != road:
                continue
            delta = other.position - progress  # both vehicles are on the approach
            if not -2.0 <= delta <= 16.0 or other.speed < 1.0:
                continue
            # A moving boundary must already flank the rider or be reachable
            # during the preview. A pair pulling away is not a passing slot.
            closing = max(0.0, vehicle.speed - other.speed)
            if delta > (vehicle.length + other.length) / 2.0 + 2.0 * closing:
                continue
            # Estimate the flanking body's shift when the rider comes abreast.
            meeting = min(2.0, max(0.0, delta) / max(1.0, vehicle.speed - other.speed))
            fraction = min(1.0, meeting / max(DT, other.lateral_duration))
            shift = other.current_lateral_shift
            predicted = shift + fraction * (other.target_lateral_shift - shift)
            width = self._half_width(other)
            # Keep each boundary on its current side, even if it is crossing
            # the rider's path. Its intrusion must close this gap.
            if shift < current and (left is None or predicted + width > left[0]):
                left = (predicted + width, other.position)
            elif shift > current and (right is None or predicted - width < right[0]):
                right = (predicted - width, other.position)
        if left is None or right is None or abs(left[1] - right[1]) > 8.0:
            return base
        first, last = self._corridor(road, "motorbike", 1, "through")
        margin = vehicle.half_width + LATERAL_CLEARANCE
        half_lane = SUBLANE_WIDTH / 2.0
        lo = max(first * SUBLANE_WIDTH, base - half_lane, left[0] + margin)
        hi = min(last * SUBLANE_WIDTH, base + half_lane, right[0] - margin)
        if lo > hi:
            return base
        target = (lo + hi) / 2.0
        duration = vehicle.lane_change_duration(abs(target - current))
        # Check where longitudinal bodies can overlap during the approach to
        # the slot and one bike length beyond the flanking pair. The movement
        # pass separately checks the actual swept body on every integration tick.
        horizon = max(duration, (max(left[1], right[1]) - progress + vehicle.length)
                      / max(1.0, vehicle.speed))
        for other in nearby:
            if other is vehicle or other.road != road:
                continue
            start_gap = other.position - progress
            end_gap = start_gap + (other.speed - vehicle.speed) * horizon
            safe_distance = (vehicle.length + other.length) / 2 + max(0.5, vehicle.gap)
            if min(start_gap, end_gap) > safe_distance or max(start_gap, end_gap) < -safe_distance:
                continue
            other_lo = min(other.current_lateral_shift, other.target_lateral_shift)
            other_hi = max(other.current_lateral_shift, other.target_lateral_shift)
            reach = margin + self._half_width(other)
            if max(other_lo - target, target - other_hi) < reach:
                # An outward-moving boundary may open the gap before we arrive.
                # An unrelated body in the outlet or fast rear vehicle vetoes it.
                moving_away = (other_hi < target and other.target_lateral_shift < other.current_lateral_shift
                               or other_lo > target and other.target_lateral_shift > other.current_lateral_shift)
                if not moving_away or abs(target - other.target_lateral_shift) < reach:
                    return base
        return target

    @staticmethod
    @cython.annotation_typing(True)
    def _half_width(vehicle: Vehicle):
        # Physical widths from the model: 0.7 m motorbikes, 1.7 m cars and
        # 2.45 m heavy vehicles (``vehicle_params``), plus the corner reach
        # of a long body on a bending path.
        return vehicle.half_width + vehicle.body_sweep

    @cython.annotation_typing(True)
    def _route_pose(self, vehicle: Vehicle, s):
        """Pose of the vehicle's own sublane path at route coordinate ``s``."""
        road, _ = self._road_state(vehicle)
        if s <= vehicle.approach_end:
            target, progress = vehicle.in_road, s
        elif s <= vehicle.connector_end:
            target, progress = vehicle.conn_road, s - vehicle.approach_end
        else:
            target, progress = vehicle.out_road, s - vehicle.connector_end
        shift = vehicle.current_lateral_shift
        if vehicle.gap_path is not None and target == vehicle.gap_path.road:
            return vehicle.gap_path.pose(self._geometry_roads[target], s,
                vehicle.length/2 - vehicle.front_overhang if vehicle.wheelbase > 0 else 0.0)
        if road == target:
            shift = self._regular_shift(target, vehicle.occupied, shift)
            return self._geometry_roads[target].pose(progress, shift)
        order = (vehicle.in_road, vehicle.conn_road, vehicle.out_road)
        here, there = order.index(road) if road in order else 0, order.index(target)
        # Lateral shifts are road-local: carry the shift across each seam.
        while here < there:
            shift = self._continuous_seam_pose(order[here], order[here + 1], shift)[1]
            here += 1
        while here > there:
            shift = self._inverse_seam_shift(order[here - 1], order[here], shift)
            here -= 1
        shift = self._regular_shift(target, vehicle.occupied, shift)
        return self._geometry_roads[target].pose(progress, shift)

    def _walk(self, vehicle, s0, distance, step=0.5):
        """Route coordinate reached from ``s0`` after ``distance`` metres
        (negative: backwards) measured along the vehicle's own sublane path.

        Route coordinates are progress on the roads' reference lines; on the
        outside of a turn a metre of reference progress is up to ~1.35 m of
        path, on the inside ~0.5 m. Body units placed by reference offsets
        drifted apart or into each other on turns.
        """
        if abs(distance) < 1e-9:
            return s0
        direction = 1.0 if distance > 0 else -1.0
        target = abs(distance)
        here = self._route_pose(vehicle, s0)
        travelled, s = 0.0, s0
        for _ in range(int(4.0 * target / step) + 8):
            s_next = s + direction * step
            there = self._route_pose(vehicle, s_next)
            d = math.hypot(there.x - here.x, there.y - here.y)
            if travelled + d >= target:
                return s + direction * step * ((target - travelled) / d if d > 1e-9 else 0.0)
            travelled += d
            here, s = there, s_next
        return s

    def _walk_many(self, vehicle, s0, distances, step=0.5):
        """``[self._walk(vehicle, s0, d) for d in distances]`` for distances
        of one sign, in one pass along the path (identical arithmetic: the
        walks only differ in where they stop)."""
        if not (all(d >= 0 for d in distances) or all(d <= 0 for d in distances)):
            return [self._walk(vehicle, s0, d, step) for d in distances]
        results = [None] * len(distances)
        pending = []
        for k, distance in enumerate(distances):
            if abs(distance) < 1e-9:
                results[k] = s0
            else:
                pending.append((abs(distance), int(4.0 * abs(distance) / step) + 8, k))
        if not pending:
            return results
        direction = 1.0 if distances[pending[0][2]] > 0 else -1.0
        pending.sort()
        here = self._route_pose(vehicle, s0)
        travelled, s = 0.0, s0
        iteration = 0
        index = 0
        while index < len(pending):
            target, limit, k = pending[index]
            if iteration >= limit:
                results[k] = s
                index += 1
                continue
            s_next = s + direction * step
            there = self._route_pose(vehicle, s_next)
            d = math.hypot(there.x - here.x, there.y - here.y)
            while index < len(pending):
                target, limit, k = pending[index]
                if travelled + d >= target:
                    results[k] = s + direction * step * ((target - travelled) / d if d > 1e-9 else 0.0)
                    index += 1
                else:
                    break
            travelled += d
            here, s = there, s_next
            iteration += 1
        return results

    AXLE_STEP = 0.25  # m of front-axle travel per tractrix integration step

    def _axles(self, vehicle):
        """Front axle pose and rear axle point of a two-axle rigid body.

        Kinematic single-track model at low lateral slip: the front axle
        centre follows the vehicle's sublane path; the rear axle stays one
        wheelbase behind it, always moving towards it (a tractrix). The rear
        axle therefore runs inside the front axle's path on a turn
        (off-tracking): R_rear = sqrt(R_front^2 - wheelbase^2), e.g. 9.9 m
        for the SU truck at its 11.6 m minimum radius, whose inner rear
        wheel then runs at 8.7 m (AASHTO: minimum inside radius 8.6 m).
        The rear axle is committed once per tick (``_commit_axles``); this
        integrates from that state to the current position, so guards that
        try several positions within a tick see consistent bodies.
        """
        key = (vehicle.creation_id, vehicle.position, vehicle.current_lateral_shift, self.cycle)
        cached = self._axle_cache.get(key)
        if cached is not None:
            return cached
        s_front = self._walk(vehicle, vehicle.position,
                             vehicle.length / 2.0 - vehicle.front_overhang)
        front = self._route_pose(vehicle, s_front)
        wheelbase = vehicle.wheelbase
        if vehicle.rear_axle is None or not math.isfinite(vehicle.front_axle_s):
            rear_pose = self._route_pose(vehicle, self._walk(vehicle, s_front, -wheelbase))
            rear = (rear_pose.x, rear_pose.y)
        else:
            rear = vehicle.rear_axle
            travel = s_front - vehicle.front_axle_s
            steps = max(1, int(math.ceil(abs(travel) / self.AXLE_STEP)))
            for k in range(1, steps + 1):
                point = (front if k == steps else self._route_pose(
                    vehicle, vehicle.front_axle_s + travel * k / steps))
                dx, dy = point.x - rear[0], point.y - rear[1]
                norm = math.hypot(dx, dy)
                if norm > 1e-9:
                    rear = (point.x - wheelbase * dx / norm, point.y - wheelbase * dy / norm)
        result = (front, rear, s_front)
        if len(self._axle_cache) > 4096:
            self._axle_cache.clear()
        self._axle_cache[key] = result
        return result

    def _commit_axles(self):
        """Store this tick's rear axle of every two-axle body."""
        for vehicle in self.vehicles:
            if vehicle.wheelbase > 0.0:
                _, rear, s_front = self._axles(vehicle)
                vehicle.rear_axle = rear
                vehicle.front_axle_s = s_front
        self._axle_cache.clear()

    def _rigid_pose(self, vehicle):
        """Centre and heading of a two-axle rigid body (one rectangle from
        the rear overhang behind the rear axle to the front overhang ahead
        of the front axle)."""
        front, rear, _ = self._axles(vehicle)
        dx, dy = front.x - rear[0], front.y - rear[1]
        norm = math.hypot(dx, dy) or 1.0
        tx, ty = dx / norm, dy / norm
        rear_overhang = vehicle.length - vehicle.wheelbase - vehicle.front_overhang
        # Body centre: midway between rear end and front end.
        offset = (vehicle.wheelbase + vehicle.front_overhang - rear_overhang) / 2.0
        cx, cy = rear[0] + tx * offset, rear[1] + ty * offset
        return Pose(cx, cy, tx, ty, math.atan2(ty, tx), 0.0)

    def _body_axis_points(self, vehicle):
        """Rear quarter, centre and front quarter of a rigid two-axle body,
        as (x, y, tx, ty)."""
        pose = self._rigid_pose(vehicle)
        quarter = vehicle.length / 4.0
        return tuple((pose.x + pose.tx * k * quarter, pose.y + pose.ty * k * quarter,
                      pose.tx, pose.ty) for k in (-1, 0, 1))

    def _body_polygons(self, vehicle, road=None, inflate=0.0):
        """Footprint of a body (a list with one rectangle).

        Cars and motorbikes: a rigid rectangle tangent to their path at the
        centre, as before. Heavy vehicles: one rigid rectangle placed by its
        two axles (``_rigid_pose``).
        """
        width = 2 * (vehicle.half_width + inflate)
        if vehicle.wheelbase > 0.0:
            return [body_polygon(self._rigid_pose(vehicle), length=vehicle.length, width=width)]
        if road is None:
            road, progress = self._road_state(vehicle)
        else:
            progress = (vehicle.position if road == vehicle.in_road else
                        vehicle.position - vehicle.approach_end if road == vehicle.conn_road
                        else vehicle.position - vehicle.connector_end)
        pose = (vehicle.gap_path.pose(self._geometry_roads[road], vehicle.position)
                if vehicle.gap_path is not None and road == vehicle.gap_path.road else
                self._geometry_roads[road].pose(
                     progress, self._regular_shift(road, vehicle.occupied,
                                                   vehicle.current_lateral_shift)))
        return [body_polygon(pose, length=vehicle.length, width=width)]

    def _body_entry(self, vehicle, memo):
        """``_body_polygons(vehicle)`` and its bounding box, memoised.

        Within a tick the body guards evaluate every body again and again
        while only a few of them move. A car or motorbike body is a function
        of its road, position, sideways offset and gap path, so the entry is
        reused (the same list object) while those are unchanged. Two-axle
        bodies are always evaluated afresh (their axle cache). The result is
        the same as without the memo, bit for bit.
        """
        if vehicle.wheelbase > 0.0:
            polys = self._body_polygons(vehicle)
        else:
            road = self._road_state(vehicle)[0]
            key = (road, vehicle.position, vehicle.current_lateral_shift, vehicle.gap_path)
            hit = memo.get(vehicle.creation_id)
            if hit is not None and hit[0] == key:
                return hit[1], hit[2]
            polys = self._body_polygons(vehicle)
        xs = [p[0] for poly in polys for p in poly]
        ys = [p[1] for poly in polys for p in poly]
        box = (min(xs), min(ys), max(xs), max(ys))
        if vehicle.wheelbase <= 0.0:
            memo[vehicle.creation_id] = (key, polys, box)
        return polys, box

    def _update_body_sweep(self):
        """Sideways reach of a rigid two-axle body beyond its path band.

        On a turn the rear axle runs inside the path (off-tracking) and the
        front overhang swings outside it; at the stop-line jogs the straight
        body cuts the corner. The largest sideways distance between the body
        axis and the path, at the front end, the axles and the rear end, is
        added to the half width used by the lateral rules, so neighbours
        keep clear of the whole swept body. Cars and motorbikes keep the
        model's original band.
        """
        memo = getattr(self, "_sweep_memo", None)
        if memo is None:
            memo = self._sweep_memo = {}
        live = set()
        for vehicle in self.vehicles:
            if vehicle.wheelbase <= 0.0:
                if vehicle.occupied > 1:
                    # (22/12/2026) A car is tangent to its path at its centre:
                    # on a radius R its corners stand L^2 / 8R beside the path
                    # (0.14 m on the 18 m of a left turn). Two cars one sublane
                    # apart sideways overlapped there without one leading.
                    reach = (self._corner_reach(vehicle) if vehicle.road == vehicle.conn_road and
                             self.car_corner_reach else 0.0)
                    path = vehicle.gap_path
                    if (path is not None and path.road == vehicle.road and
                            self.yawed_car_reach):
                        # A planned sideways move yaws the car by the slope of its
                        # path (up to 0.30 rad: the corners of a 4.5 m car reach 0.6 m
                        # out of its band). A rider who saw the band alone passed at
                        # 9 m/s and hit the corner (22/12/2026).
                        slope = abs(path.slope(vehicle.position))
                        reach = max(reach, vehicle.length / 2.0 * slope /
                                    math.sqrt(1.0 + slope * slope))
                    vehicle.body_sweep = reach
                continue
            # The reach is a function of the body's state alone (road,
            # position, sideways offset, gap path and committed rear axle):
            # a standing truck or bus keeps it tick after tick.
            key = (self._road_state(vehicle)[0], vehicle.position,
                   vehicle.current_lateral_shift, vehicle.gap_path,
                   vehicle.rear_axle, vehicle.front_axle_s)
            live.add(vehicle.creation_id)
            hit = memo.get(vehicle.creation_id)
            if hit is not None and hit[0] == key:
                vehicle.body_sweep = hit[1]
                continue
            # Everywhere: a lane change yaws the body as well (the front axle
            # moves sideways first, the rear axle follows).
            front, rear, s_front = self._axles(vehicle)
            dx, dy = front.x - rear[0], front.y - rear[1]
            norm = math.hypot(dx, dy) or 1.0
            tx, ty = dx / norm, dy / norm
            rear_overhang = vehicle.length - vehicle.wheelbase - vehicle.front_overhang
            reach = 0.0
            # Distances behind the front axle along the body axis.
            backs = (-vehicle.front_overhang, 0.0, vehicle.wheelbase / 2.0,
                     vehicle.wheelbase, vehicle.wheelbase + rear_overhang)
            # The three walks backwards share one pass along the path.
            walked = self._walk_many(vehicle, s_front, [-b for b in backs[2:]])
            path_s = [self._walk(vehicle, s_front, -backs[0]),
                      self._walk(vehicle, s_front, -backs[1])] + walked
            for back, s_path in zip(backs, path_s):
                ax, ay = front.x - tx * back, front.y - ty * back
                path = self._route_pose(vehicle, s_path)
                side = abs((ax - path.x) * path.ty - (ay - path.y) * path.tx)
                reach = max(reach, side)
            vehicle.body_sweep = min(2.5, reach + 0.1) if reach > 0.05 else 0.0
            memo[vehicle.creation_id] = (key, vehicle.body_sweep)
        for vid in [vid for vid in memo if vid not in live]:
            del memo[vid]

    # Corner reach of cars on curved connectors (``_corner_reach``).
    car_corner_reach = True
    # Corner reach of cars yawed by a planned sideways move (``_update_body_sweep``).
    yawed_car_reach = True
    # A sideways step near or past the stop line keeps clear of the bodies of its approach on
    # the other side of the line and on other connectors (``_closes_on_neighbour``).
    side_check_at_line = True
    # A rider beside a heavy vehicle on the inner side of a left turn (``_heavy_turn_leader``).
    inner_rider_check = True

    def _corner_reach(self, vehicle):
        """Sideways distance between the ends of a rigid body that is tangent to its
        path at its centre and the path (m; 0 below 3 cm)."""
        geometry = self._geometry_roads[vehicle.conn_road]
        s = vehicle.position - vehicle.approach_end
        half = vehicle.length / 2.0
        cache = self.__dict__.setdefault("_corner_cache", {})
        key = (vehicle.conn_road, int(round(s * 2.0)), int(round(vehicle.current_lateral_shift * 5.0)),
               vehicle.length)
        reach = cache.get(key)
        if reach is None:
            centre = geometry.pose(s, vehicle.current_lateral_shift)
            reach = 0.0
            for end in (s - half, s + half):
                if 0.0 <= end <= geometry.length:
                    q = geometry.pose(end, vehicle.current_lateral_shift)
                    reach = max(reach, abs((q.x - centre.x) * centre.ty -
                                           (q.y - centre.y) * centre.tx))
            reach = cache[key] = min(0.6, reach) if reach > 0.03 else 0.0
        return reach

    def _path_min_radius(self, road, shift, window=8):
        """Tightest radius (m) of a path, measured over ``window`` x 0.5 m."""
        geometry = self._geometry_roads[road]
        poses = [geometry.pose(min(geometry.length, i * 0.5), shift)
                 for i in range(int(geometry.length / 0.5) + 1)]
        best = math.inf
        for i in range(len(poses) - window):
            a, b = poses[i], poses[i + window]
            turn = abs((math.atan2(b.ty, b.tx) - math.atan2(a.ty, a.tx) + math.pi)
                       % (2 * math.pi) - math.pi)
            arc = sum(math.hypot(poses[j + 1].x - poses[j].x, poses[j + 1].y - poses[j].y)
                      for j in range(i, i + window))
            if turn > 1e-6:
                best = min(best, arc / turn)
        return best

    @cython.annotation_typing(True)
    def _interaction_reach(self, vehicle: Vehicle, other: Vehicle, other_position, position):
        """Lateral distance below which ``other`` leads or follows ``vehicle``.

        The corner reach of a long body (``body_sweep``) widens the band for
        bodies ahead of or behind it, so they keep clear of its swinging ends.
        A body already alongside is not turned into a leader with a negative
        gap when the reach grows on a bend; the physical body guards keep the
        two apart. Without long bodies this is the original rule.
        """
        reach: cython.double
        reach = vehicle.half_width + other.half_width + LATERAL_CLEARANCE
        if vehicle.body_sweep or other.body_sweep:
            if (other_position is None or abs(other_position - position) >=
                    (vehicle.length + other.length) / 2):
                reach += vehicle.body_sweep + other.body_sweep
        return reach

    def _exit_rejoining_leader(self, vehicle, gap):
        """Watch a rider returning from an offset at a connector-to-exit seam.

        The road projection can put the rider outside the exit sublanes.
        Its current centre alone misses its return path and can bring a truck
        abreast of it just as the truck's rear swings through the seam.
        """
        progress = vehicle.position - vehicle.connector_end
        visible = vehicle.length + vehicle.speed * vehicle.headway + 4.0
        if progress < -visible or progress > vehicle.length:
            return None, gap
        shift = vehicle.current_lateral_shift
        if vehicle.road == vehicle.conn_road:
            along, shift = self._continuous_seam_pose(vehicle.conn_road, vehicle.out_road, shift)
            progress += along
        leader = None
        last_lane = (self._lane_count(vehicle.out_road, "motorbike") - 1) * SUBLANE_WIDTH
        for other in self._nearby(vehicle.out_road, 0.0, max(0.0, progress) + visible):
            if (other.road != vehicle.out_road or other.kind != "motorbike" or
                    other.lane_change_progress >= 1.0):
                continue
            current = other.current_lateral_shift
            target = other.target_lateral_shift
            if (0.0 <= current <= last_lane or abs(target - shift) >= abs(current - shift)):
                continue
            separation = other.position - other.connector_end - progress
            reach = self._half_width(vehicle) + other.half_width + LATERAL_CLEARANCE
            if separation <= 0.0 or max(min(current, target) - shift,
                                        shift - max(current, target)) >= reach:
                continue
            bumper_gap = separation - (vehicle.length + other.length) / 2
            if bumper_gap < gap:
                leader, gap = other, bumper_gap
        return leader, gap

    def _length_slack(self):
        """Excess length (m) of the longest vehicle over a passenger car."""
        return max(0.0, self._max_vehicle_length - LIGHT_VEHICLE_LENGTH)

    @cython.annotation_typing(True)
    def _footprint(self, vehicle: Vehicle):
        first, last = vehicle.lane, vehicle.lane + vehicle.occupied
        if vehicle.lane_change_progress < 1.0 and vehicle.lane_change_from >= 0:
            first = min(first, vehicle.lane_change_from)
            last = max(last, vehicle.lane_change_from + vehicle.occupied)
        return range(first, last)

    def _continuous_seam_pose(self, old_road, next_road, old_shift):
        """Return next-road progress and lateral shift at the old center point."""
        # Pure function of the fixed road geometry: memoised.
        key = (old_road, next_road, old_shift)
        cache = self.__dict__.setdefault("_seam_pose_cache", {})
        cached = cache.get(key)
        if cached is not None:
            return cached
        if len(cache) >= 50000:
            cache.clear()
        result = cache[key] = self._continuous_seam_pose_uncached(old_road, next_road, old_shift)
        return result

    def _continuous_seam_pose_uncached(self, old_road, next_road, old_shift):
        old, new = self._geometry_roads[old_road], self._geometry_roads[next_road]
        before = old.pose(old.length, old_shift)
        origin = new.pose(0.0, new.num_lanes * SUBLANE_WIDTH - SUBLANE_WIDTH / 2.0)
        nx, ny = origin.ty, -origin.tx
        dx, dy = before.x - origin.x, before.y - origin.y
        along = dx * origin.tx + dy * origin.ty
        offset = dx * nx + dy * ny
        shift = new.num_lanes * SUBLANE_WIDTH - SUBLANE_WIDTH / 2.0 - offset
        return along, shift

    def _lane_count(self, road, kind):
        return traffic_sublanes(self.roads[road], kind)

    def _regular_shift(self, road, occupied, shift):
        """Keep continuous motion within the sublanes permitted for this body."""
        props = self.roads[road]
        if props.get("brt_sublanes") or props.get("brt_exit"):
            # The width validation guarantees that only motorbikes occupy
            # one sublane. Neither car nor aggregate heavy vehicles qualify.
            kind = "motorbike" if occupied == 1 else "car"
            maximum = (traffic_sublanes(props, kind) - (occupied + 1) / 2.0) * SUBLANE_WIDTH
            if occupied > 1 and props.get("brt_exit") and road in BRT_LEFT_BODY_CLEARANCE:
                # The rear axle can swing past the tangent footprint of a
                # heavy vehicle, so keep BRT_LEFT_BODY_MARGIN on top of the
                # discrete lane buffer on these two curves.
                maximum -= BRT_LEFT_BODY_MARGIN
            return min(shift, maximum)
        return shift

    def _regular_spawn_lane(self, road, occupied, lane, kind):
        """Keep valid motorcycle requests and remap cars/heavy out of BRT."""
        physical = road.get("physical_num_lanes", road["num_lanes"])
        maximum = traffic_sublanes(road, kind) - occupied
        if maximum < 0 or not 0 <= lane <= physical - occupied:
            raise ValueError("Invalid lane")
        return min(lane, maximum)

    def _set_brt_exit_limits(self):
        """Give each connector the appropriate downstream usable width."""
        for rid, road in self.roads.items():
            if road["kind"] != "connector":
                continue
            exit_id = f"{road['to_arm']}_out"
            out = self.roads.get(exit_id)
            if not out or not out.get("brt_sublanes"):
                continue
            full = road["num_lanes"]
            usable = _brt_regular_feeder_sublanes(
                rid, self._geometry_roads[rid], self._geometry_roads[exit_id], out["num_lanes"])
            if usable < 1:
                raise ValueError(f"No regular lanes on connector {rid}")
            road["brt_exit"] = exit_id
            road["physical_num_lanes"] = full
            road["motorbike_num_lanes"] = _brt_exit_sublanes(
                self._geometry_roads[rid], self._geometry_roads[exit_id],
                traffic_sublanes(out, "motorbike"))
            road["num_lanes"] = usable

    def _inverse_seam_shift(self, old_road, next_road, next_shift):
        """Recover the upstream shift at the same seam via its affine forward map."""
        origin = self._continuous_seam_pose(old_road, next_road, 0.0)[1]
        scale = self._continuous_seam_pose(old_road, next_road, 1.0)[1] - origin
        return (next_shift - origin) / scale if abs(scale) > 1e-9 else next_shift

    def _corridor(self, road_id, kind, occupied, maneuver):
        """``_corridor_now``, remembered during a step (see ``step``)."""
        memo = self._corridor_memo
        if memo is None:
            return self._corridor_now(road_id, kind, occupied, maneuver)
        key = (road_id, kind, occupied, maneuver)
        found = memo.get(key)
        if found is None:
            found = memo[key] = self._corridor_now(road_id, kind, occupied, maneuver)
        return found

    _corridor_memo = None

    def _corridor_now(self, road_id, kind, occupied, maneuver):
        """Corridor (first, last) of a vehicle class on an approach.

        On an approach with a BRT lane (20/12/2026) the innermost mixed-
        traffic lane is where the cars turning left or making a U-turn
        queue (they may not use the BRT lane); through motorbikes keep out
        of it, so a car waiting there for its gap holds no through rider
        behind it and no through rider stands beside it in the box.
        """
        road = self.roads[road_id]
        lanes = traffic_sublanes(road, kind)
        first, last = turn_lane_bounds(lanes, occupied, maneuver)
        wide = self.left_corridor_lanes.get(road.get("arm"), 1) if self.left_corridor_lanes else 1
        if wide > 1:
            inner = max(0, lanes - wide * LANE_SUBLANES)
            if maneuver == "left":
                first = min(last, inner)
            elif maneuver == "through" and (occupied > 1 or not self.riders_share_left_lanes):
                last = max(first, min(last, inner - occupied))
        if maneuver == "through" and occupied == 1 and road.get("brt_sublanes"):
            if getattr(self, "brt_through_open", False):
                last = max(first, traffic_sublanes(road, kind) - 1)
            elif getattr(self, "brt_through_keep_out", False):
                cap = road["num_lanes"] - LANE_SUBLANES - 1
                last = max(first, min(last, cap))
        if (maneuver == "through" and occupied > 1 and road.get("brt_sublanes") and
                self.car_through_wide):
            last = max(first, traffic_sublanes(road, kind) - occupied)
        if (maneuver == "left" and occupied > 1 and road.get("brt_sublanes") and
                self.left_cars_inner):
            first = last
        return first, last

    def _lane_positions(self, road_id, occupied, first, last):
        """Outermost sublanes from ``first`` to ``last`` at which a car or heavy vehicle
        keeps to one marked lane (``cars_in_lanes``); all of them where it has no lane."""
        if occupied > 1 and self.cars_in_lanes:
            road = self.roads[road_id]
            inner = road.get("physical_num_lanes", road["num_lanes"]) - occupied
            kept = [k for k in range(first, last + 1) if (inner - k) % LANE_SUBLANES == 0]
            if kept:
                return kept
        return list(range(first, last + 1))

    @staticmethod
    def _through_corridor(lane_count):
        """Sublanes of the through corridor of a motorbike on an approach."""
        return turn_lane_bounds(lane_count, 1, "through")

    @staticmethod
    def _left_corridor(lane_count, occupied=1):
        """Sublanes of the left-turn corridor of an approach (first, last)."""
        return turn_lane_bounds(lane_count, occupied, "left")

    @cython.annotation_typing(True)
    def _route_target_lane(self, vehicle: Vehicle):
        if vehicle.road != vehicle.in_road:
            return vehicle.lane
        if self._merge_given_up and vehicle.creation_id in self._merge_given_up:
            return vehicle.lane
        if vehicle.maneuver == "uturn":
            # the approach lane of the option drawn at creation
            option = self._uturn_option(vehicle)
            if option is not None:
                return option["lane"]
        minimum, maximum = self._corridor(
            vehicle.in_road, vehicle.kind, vehicle.occupied, vehicle.maneuver)
        if (vehicle.lane < minimum and self.kerb_on_green and vehicle.occupied == 1 and
                vehicle.maneuver == "through"):
            # It moved over on green (``_kerb_open``) and may go on from there.
            minimum = self._kerb_first(vehicle.arm)
        return min(max(vehicle.lane, minimum), maximum)

    def _kerb_first(self, arm):
        """Outermost approach sublane from which a rider going straight on stays
        inside its connector and its exit (``kerb_on_green``)."""
        cache = self.__dict__.setdefault("_kerb_first_cache", {})
        first = cache.get(arm)
        if first is None:
            road = f"{arm}_in"
            connector = self._connectors_by_turn[arm, "through"]
            exit_road = f"{connector['to_arm']}_out"
            first = self._corridor(road, "motorbike", 1, "through")[0]
            while first > 0:
                shift = self._continuous_seam_pose(
                    road, connector["id"], (first - 1) * SUBLANE_WIDTH)[1]
                if (shift < -0.05 or self._continuous_seam_pose(
                        connector["id"], exit_road, shift)[1] < -0.05):
                    break
                first -= 1
            cache[arm] = first
        return first

    def _kerb_open(self, vehicle, road, progress, stop_gap):
        """Whether a rider going straight on may move into the kerb-side sublanes:
        its signal is green, stays green until the rider has reached the line, and
        no right turner is within ``KERB_CLEAR`` m."""
        if not self._movement_is_green(vehicle.arm, vehicle.maneuver):
            return False
        left = self._green_remaining_for(vehicle.arm, vehicle.maneuver)
        if left is not None and left < stop_gap / max(4.0, vehicle.speed) + 2.0:
            return False
        for other in self._nearby(road, progress - self.KERB_CLEAR, progress + self.KERB_CLEAR):
            if other.maneuver == "right" and other.road == road:
                return False
        return True

    @cython.annotation_typing(True)
    def _release_mutual_merge(self, vehicle: Vehicle, buffer_stop):
        """Hold point of a merger blocked by a body standing beside it.

        Two vehicles that both still have to merge into their route corridor
        can stand side by side at their merge buffers, each sitting in the
        sublanes the other needs: with 3-sublane heavy vehicles the through
        corridor has only two, overlapping, positions, so two heavy vehicles
        abreast never resolve it (seen as a stalled approach at 10 % heavy
        vehicles). The vehicle further ahead (or created first) is let past
        its buffer, one body length ahead of the other, so it can move over
        in front of it; the other then merges behind. The real stop line
        still applies.
        """
        other: Vehicle
        reach_long = (vehicle.length + self._max_vehicle_length) / 2 + 1.0
        release = buffer_stop
        nearby = (self._nearby(vehicle.road, vehicle.position - reach_long,
                               vehicle.position + reach_long)
                  if vehicle.road == vehicle.in_road and getattr(self, "_road_index", None)
                  else self.vehicles)
        for other in nearby:
            if (other is vehicle or other.road != vehicle.road or other.speed >= 0.5 or
                    abs(other.position - vehicle.position) > reach_long):
                continue
            if abs(other.position - vehicle.position) >= (vehicle.length + other.length) / 2:
                continue  # not beside each other
            other_merging = other.lane != self._route_target_lane(other)
            if other_merging and ((vehicle.position, -vehicle.creation_id) <
                                  (other.position, -other.creation_id)):
                continue  # the other one goes first
            # A body standing beside it that is not merging itself (a queue
            # in the corridor it must reach) is passed as well: the merger
            # rides on along its own sublane looking for a gap further on
            # instead of standing at its buffer for the whole queue (a through
            # motorbike in the left-turn sublanes waited 68 s beside a queued
            # left-turning truck with 36 m of free road ahead of it, seed
            # 42000305, x1.1, 28/11/2026). The real stop line still applies.
            # Is ``other`` in the way of this vehicle's next sublane step?
            step = 1 if self._route_target_lane(vehicle) > vehicle.lane else -1
            target = (vehicle.lane + step + (vehicle.occupied - 1) / 2.0) * SUBLANE_WIDTH
            # Same widths as the lane-change sweep check (``_change_lane``):
            # a long body's corner reach blocks the merge there, so it must
            # count here too, or neither vehicle is ever let go first.
            if abs(target - other.current_lateral_shift) >= (
                    self._half_width(vehicle) + self._half_width(other) + LATERAL_CLEARANCE):
                continue
            ahead = other.position + (other.length + vehicle.length) / 2 + max(
                vehicle.gap, other.gap) + 1.0
            release = max(release, ahead)
        return min(release, self._stop_position(vehicle))

    @cached_property
    def _connectors_by_turn(self):
        connectors = {}
        for road in self.roads.values():
            if road["kind"] == "connector":
                connectors.setdefault((road["arm"], road["turn"]), road)
        return connectors

    def _exit_feeders(self, exit_road):
        """Connectors that end on ``exit_road``."""
        feeders = self.__dict__.setdefault("_exit_feeder_cache", {})
        found = feeders.get(exit_road)
        if found is None:
            arm = exit_road[:-len("_out")]
            found = feeders[exit_road] = tuple(
                road_id for road_id, road in self.roads.items()
                if road.get("kind") == "connector" and road.get("to_arm") == arm)
        return found

    def _right_target(self, arm):
        return self._connectors_by_turn[arm, "right"]["to_arm"]

    def _mapped_lane(self, vehicle, lane, old_road, next_road):
        old_max = self._lane_count(old_road, vehicle.kind) - vehicle.occupied
        next_max = self._lane_count(next_road, vehicle.kind) - vehicle.occupied
        if self.mode == "gama_2025_6_4":
            return min(lane, next_max)
        if vehicle.maneuver == "uturn" and old_road == vehicle.conn_road:
            # The U-turn connector ends some sublanes into its exit
            # (build_layout.py): map through the seam geometry, not the median.
            shift = (lane + (vehicle.occupied - 1) / 2.0) * SUBLANE_WIDTH
            seam_shift = self._continuous_seam_pose(old_road, next_road, shift)[1]
            return min(next_max, max(0, int(round(
                seam_shift / SUBLANE_WIDTH - (vehicle.occupied - 1) / 2.0))))
        if (vehicle.maneuver == "uturn" and old_road == vehicle.out_road
                and next_road == vehicle.conn_road):
            # Back from the exit onto the connector (``_resolve_road_conflicts``
            # holding a vehicle at the end of its connector): the inverse of
            # the mapping above, never the median alignment.
            for cand in range(next_max + 1):
                if self._mapped_lane(vehicle, cand, next_road, old_road) == lane:
                    return cand
            return min(lane, next_max)
        if vehicle.maneuver == "right":
            # Right-turn connectors are built from the curb (build_layout.py):
            # sublane k of the approach, the connector and the exit coincide.
            if vehicle.wheelbase > 0.0 and next_road == vehicle.conn_road:
                # A heavy vehicle swings out to a sublane it can steer round.
                wide = self._heavy_right_lane.get(next_road)
                return min(next_max, max(lane, wide if wide is not None else next_max))
            return min(lane, next_max)
        if self.mode != "safe":
            # Align all maneuvers to the median edge so discrete sublane IDs
            # match continuous lateral_shift across narrower connectors.
            return min(next_max, max(0, lane + next_max - old_max))
        # The sublane the continuous shift lands in. Same as the median
        # alignment above wherever the roads are median-aligned; it also
        # follows a connector whose start was skewed under its corridor
        # (``align_connector_starts``).
        key = (old_road, next_road, vehicle.occupied, lane)
        cache = self.__dict__.setdefault("_mapped_lane_cache", {})
        mapped = cache.get(key)
        if mapped is None:
            half = (vehicle.occupied - 1) / 2.0
            shift = self._continuous_seam_pose(
                old_road, next_road, (lane + half) * SUBLANE_WIDTH)[1]
            mapped = cache[key] = int(round(shift / SUBLANE_WIDTH - half))
        return min(next_max, max(0, mapped))

    CURVE_STEP = 0.5       # m of reference progress between profile samples
    CURVE_SHIFT_BIN = 0.35  # m of lateral shift per cached profile
    # ``curve_kinematics_fix`` (04/12/2026). U-turn connectors have radii of
    # 1.9 to 10 m, where 0.175 m of shift off the cached one is up to 9 % of
    # the radius: their profiles are cached per tenth of a sublane, so every
    # sublane position (multiples of half a sublane) is exact.
    CURVE_FINE_BIN = SUBLANE_WIDTH / 10.0
    CURVE_RIPPLE = 1.03    # margin on the curvature of a U-turn connector's cap
    # Connector kinds whose cap comes from the local curvature, not the +-4 m
    # window. U-turns: the window saw R = 2.55 m on a 1.86 m arc. Right turns:
    # the window averages the arc with its straight lead-in and run-out, so a
    # vehicle at the cap turned at 3.6 to 4.2 m/s^2 on the inner sublanes (p95
    # 4.1 against 3.0 allowed once the path scale was exact). Left turns keep
    # the window: it already holds (p95 2.9, max 3.1), and their layout
    # polylines have 5-10 deg vertices every 3-4 m that the local curvature
    # reads as R = 1 m, which slowed left turners by a third.
    CURVE_LOCAL_TURNS = ("uturn", "right")
    # Clamp of the path scale (physical metres per metre of progress). The
    # floor stays: a shift beyond the inner edge of a tight curve gives an
    # offset path that folds back (scale -> 0, a vehicle would be advanced many
    # metres per tick); a real sublane reaches 0.46 at worst, and a floor
    # above the true ratio only makes the vehicle slower, never faster. The
    # ceiling of 1.6 made U-turners run up to 3x their speed; it is now far
    # above any sublane (largest true ratio 9.2, sublane 0 of NW_NW_k0).
    CURVE_SCALE_MIN = 0.5
    CURVE_SCALE_MAX = 16.0

    def _box_speed(self, arm):
        """Speed limit (m/s) inside the box for a vehicle entering from ``arm``."""
        hdt = self.junction_speed_hdt
        if hdt is not None and arm in ("NW", "SE"):
            return hdt
        return self.junction_speed

    # Drivers differ in the box as well: its limit and the curve speeds are scaled by the
    # driver's own desired speed over the mean of the class (``_driver_factor``).
    driver_box_speed = False

    def _driver_factor(self, vehicle):
        if not self.driver_box_speed:
            return 1.0
        mean = self.vehicle_params[vehicle.kind]["speed_mean"] / 3.6
        return min(1.3, max(0.7, vehicle.desired / mean))

    def _curve_profile(self, road, shift, lat_accel=None):
        """(speed caps, path scales) of ``road`` for a lateral ``shift``.

        Sample ``i`` sits at reference progress ``i * CURVE_STEP``. The speed
        cap is the physical speed the path allows there: sqrt(a_lat * R) of
        the shifted path, lowered so that every tighter point ahead can be
        reached braking at ``curve_decel``. The scale is physical path length
        per metre of reference progress: sublanes on the outside of a turn
        travel further than the reference line, inner ones less.
        """
        lat_accel = self.curve_lat_accel if lat_accel is None else lat_accel
        fix = self.curve_kinematics_fix
        curved = fix and self.roads[road].get("turn") in self.CURVE_LOCAL_TURNS
        shift_bin = self.CURVE_FINE_BIN if curved else self.CURVE_SHIFT_BIN
        key = (road, int(round(shift / shift_bin)))
        if lat_accel != self.curve_lat_accel:
            key = key + (lat_accel,)
        profile = self._curve_profiles.get(key)
        if profile is not None:
            return profile
        geometry = self._geometry_roads[road]
        length = geometry.length
        count = max(2, int(math.ceil(length / self.CURVE_STEP)) + 1)
        lateral = key[1] * shift_bin
        points = []
        for i in range(count):
            pose = geometry.pose(min(length, i * self.CURVE_STEP), lateral)
            points.append((pose.x, pose.y))
        ref_step = [min(length, (i + 1) * self.CURVE_STEP) - min(length, i * self.CURVE_STEP)
                    for i in range(count - 1)]
        seg = [math.dist(a, b) for a, b in zip(points, points[1:])]
        heading = [math.atan2(b[1] - a[1], b[0] - a[0]) if d > 1e-9 else 0.0
                   for (a, b), d in zip(zip(points, points[1:]), seg)]
        # +-4 m: a polyline concentrates its turning at vertices, and a driver
        # smooths short jogs of the lane alignment over about a car length.
        window = 8
        if self.roads[road].get("turn") == "through":
            # Through connectors are straight apart from alignment jogs of
            # about a metre near the stop lines; drivers straighten those.
            window = 20
        caps, scales = [], []
        road_cap = self._box_speed(self.roads[road].get("arm"))
        for i in range(count):
            lo, hi = max(0, i - window), min(count - 2, i + window - 1)
            arc = sum(seg[lo:hi + 1])
            ref = sum(ref_step[lo:hi + 1])
            turn = abs((heading[hi] - heading[lo] + math.pi) % (2 * math.pi) - math.pi)
            # ``turn`` is accumulated between the first and last segment
            # centres, i.e. over the arc minus half of each end segment.
            span = arc - 0.5 * (seg[lo] + seg[hi])
            if lat_accel > 0 and turn > 1e-4 and span > 1e-6:
                caps.append(min(road_cap, math.sqrt(lat_accel * span / turn)))
            else:
                caps.append(road_cap)
            scales.append(min(1.6, max(0.5, arc / ref)) if ref > 1e-9 else 1.0)
        if fix:
            # Scale: the true local ratio of each interval, the physical
            # length of the shifted path between two samples over their
            # progress (the +-4 m mean and the 1.6 ceiling gave U-turners on
            # the outer sublanes up to 1.9x their speed).
            local = [min(self.CURVE_SCALE_MAX, max(self.CURVE_SCALE_MIN, d / r))
                     if r > 1e-9 else 1.0 for d, r in zip(seg, ref_step)]
            scales = local + local[-1:]
        if curved:
            # Cap of a U-turn (or right-turn) connector from the local
            # curvature. The +-4 m net heading change saw R = 2.55 m on a 1.86 m arc of 5.8 m (it
            # includes the straight lead) and nothing at all on the S of a
            # swing connector (left and right turning cancel). Curvature at a
            # sample = |heading change| over the mean of the two segments
            # (exact on an arc to a part in 24 of the angle squared); an
            # interval takes the sharpest sample from one before to one after.
            kappa = [0.0] * count
            for j in range(1, count - 1):
                chord = 0.5 * (seg[j - 1] + seg[j])
                if chord > 1e-9:
                    kappa[j] = abs((heading[j] - heading[j - 1] + math.pi)
                                   % (2 * math.pi) - math.pi) / chord
            sharp = [max(kappa[max(0, i - 1):i + 3]) for i in range(count)]
            # The path a vehicle follows is the layout polyline offset by its
            # shift, and its curvature ripples with the polyline's vertices
            # (up to +-30 % on the 1.9 m arc of a motorbike, where a vertex is
            # 15 deg). What a vehicle experiences is the heading change
            # between the chords of two successive ticks, so each interval is
            # also measured with the chord one tick covers at its first-pass
            # cap, at eight phases (Menger curvature of three poses).
            for _ in range(3):       # the chord shortens as the cap falls
                for i in range(count - 1):
                    if sharp[i] <= 1e-9 or lat_accel <= 0:
                        continue
                    first = min(road_cap, math.sqrt(lat_accel / sharp[i]))
                    if first >= 8.0:
                        continue     # a lead-in or run-out: anticipation covers it
                    hp = max(0.15, first * DT) / scales[i]
                    for f in range(8):
                        mid = (i + 0.125 * f) * self.CURVE_STEP
                        if mid - hp < 0.0 or mid + hp > length:
                            continue
                        a, b, c = (geometry.pose(x, lateral) for x in (mid - hp, mid, mid + hp))
                        ab, bc, ac = (math.hypot(q.x - p.x, q.y - p.y)
                                      for p, q in ((a, b), (b, c), (a, c)))
                        if ab * bc * ac > 1e-12:
                            cross = (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x)
                            sharp[i] = max(sharp[i], 2.0 * abs(cross) / (ab * bc * ac))
            caps = []
            for i in range(count):
                k = self.CURVE_RIPPLE * sharp[i]
                caps.append(min(road_cap, math.sqrt(lat_accel / k))
                            if lat_accel > 0 and k > 1e-9 else road_cap)
        for i in range(count - 2, -1, -1):
            caps[i] = min(caps[i], math.sqrt(
                caps[i + 1] ** 2 + 2.0 * self.curve_decel * seg[i]))
        profile = (tuple(caps), tuple(scales))
        self._curve_profiles[key] = profile
        return profile

    @cython.annotation_typing(True)
    def _path_scale(self, vehicle: Vehicle, distance: cython.double = -1.0):
        """Physical metres travelled per metre of route progress.

        ``distance``: the physical length of the step about to be made (default
        ``speed * DT``). With ``curve_kinematics_fix`` the scale is that of the
        whole step, i.e. the step divided by the progress it covers, integrating
        the scale of each interval it crosses: at the entry of an arc the scale
        rises from 1 to 2 within a metre, and the scale of the interval the step
        starts in alone moved a U-turner up to 26 % too far."""
        if (self.mode != "safe" or
                not vehicle.approach_end <= vehicle.position < vehicle.connector_end):
            return 1.0
        scales = self._curve_profile(vehicle.conn_road, vehicle.current_lateral_shift)[1]
        step = self.CURVE_STEP
        progress = vehicle.position - vehicle.approach_end
        index = min(len(scales) - 1, max(0, int(progress / step)))
        if not self.curve_kinematics_fix:
            return scales[index]
        physical = max(0.0, vehicle.speed) * DT if distance < 0.0 else distance
        if physical <= 1e-9:
            return scales[index]
        end = vehicle.connector_end - vehicle.approach_end
        last = len(scales) - 1
        left, covered, x = physical, 0.0, progress
        while left > 1e-12:
            if index >= last or x >= end:
                covered += left          # beyond the connector: scale 1
                break
            edge = min(end, (index + 1) * step)
            room = (edge - x) * scales[index]
            if left <= room:
                covered += left / scales[index]
                break
            left -= room
            covered += edge - x
            x = edge
            index += 1
        return physical / covered if covered > 1e-12 else scales[index]

    @cython.annotation_typing(True)
    def _curve_speed_cap(self, vehicle: Vehicle):
        cap = self._base_curve_speed_cap(vehicle)
        if vehicle.gap_path is not None and vehicle.position < vehicle.gap_path.start + vehicle.gap_path.distance:
            cap = min(cap, vehicle.gap_path.speed)
        return cap

    def _base_curve_speed_cap(self, vehicle: Vehicle):
        """Speed the vehicle's path geometry allows here (m/s, physical)."""
        distance: cython.double
        if self.curve_lat_accel <= 0:
            return math.inf
        if vehicle.position >= vehicle.connector_end:
            return math.inf
        # Per-type lateral acceleration (heavy vehicles: passenger comfort).
        lat_accel = (min(vehicle.lat_accel, self.curve_lat_accel)
                     if vehicle.lat_accel > 0 else None)
        if vehicle.position >= vehicle.approach_end:
            caps = self._curve_profile(vehicle.conn_road, vehicle.current_lateral_shift,
                                       lat_accel)[0]
            index = int((vehicle.position - vehicle.approach_end) / self.CURVE_STEP)
            return caps[min(len(caps) - 1, max(0, index))]
        distance = vehicle.approach_end - vehicle.position
        if distance > 60.0:
            return math.inf
        key = (vehicle.conn_road, int(round(vehicle.current_lateral_shift / self.CURVE_SHIFT_BIN)),
               vehicle.kind)
        if lat_accel is not None:
            key = key + (lat_accel, self._mapped_lane(vehicle, vehicle.lane, vehicle.in_road,
                                                      vehicle.conn_road))
        entry = self._curve_entry.get(key)
        if entry is None:
            seam_shift = self._continuous_seam_pose(
                vehicle.in_road, vehicle.conn_road, key[1] * self.CURVE_SHIFT_BIN)[1]
            lanes = self._lane_count(vehicle.conn_road, vehicle.kind)
            # Up to one sublane beyond the connector's outer lanes: through
            # riders from the right of the NW corridor enter NW_SE at -1.05 m
            # and took the gentler curve of sublane 0 for their entry speed
            # (3.7-4.1 m/s^2 in the jog, 01/12/2026 audit).
            seam_shift = min(max(seam_shift, -SUBLANE_WIDTH), lanes * SUBLANE_WIDTH)
            if vehicle.wheelbase > 0.0:
                # It brakes for the sublane it will actually drive.
                lane = self._mapped_lane(vehicle, vehicle.lane, vehicle.in_road, vehicle.conn_road)
                seam_shift = (lane + (vehicle.occupied - 1) / 2.0) * SUBLANE_WIDTH
            entry = self._curve_profile(vehicle.conn_road, seam_shift, lat_accel)[0][0]
            self._curve_entry[key] = entry
        return math.sqrt(entry * entry + 2.0 * self.curve_decel * distance)

    @staticmethod
    @cython.annotation_typing(True)
    def _stop_position(vehicle: Vehicle):
        return (vehicle.approach_end - vehicle.length / 2 - STOP_MARGIN
                - vehicle.queue_stop_offset)

    def __init__(self, seed=1, flow_per_approach=2400.0,
                 motorbike_ratio=.85, p_left=.2, p_right=.2,
                 green_lvl=FIXED_GREEN_LVL, green_hdt=FIXED_GREEN_HDT, all_red=FIXED_ALL_RED,
                 roads_path=ROOT / "includes" / "roads.geojson",
                 demand_file=None, train_mode=False, mode="safe", yellow=4.0,
                 vehicle_params=None, startup_params=None,
                 junction_model="negotiation", negotiation_params=None,
                 min_green=10.0, jam_timeout=120.0,
                 curve_lat_accel=3.0, curve_decel=2.0, max_decel=7.5,
                 heavy_ratio=DEFAULT_HEAVY_RATIO, yellow_rule="law", countdown=True,
                 signal_control="phase", max_green=75.0, ext_step=5.0,
                 countdown_lock=8.0, decision_lead=1.0, observation_zone=0.0,
                 guard_teleport=20.0, knot_after=5.0, queue_anticipation=True,
                 dynamic_filtering=True, reactive_startup=True, gap_seek=True,
                 left_rows=True, through_rows=True, group_claim=True,
                 quick_lateral=True, left_keep_clear=True, through_rows_wide=True,
                 claim_withdraw=True, gap_seek_car=True, gap_seek_heavy=False,
                 lateral_params=None, gap_seek_junction=False, heading_cone=True,
                 p_uturn=None, uturn_exit_q_moto=0.5, uturn_exit_q_car=0.5,
                 uturn_creep=True, uturn_retarget=False,
                 curve_kinematics_fix=True, moto_shuffle_standing_only=False,
                 uturn_creep_claim=True, yellow_standing_stop=False,
                 yellow_go_lapse=True, apart_symmetric=True,
                 diverge_ring_release=True, blocked_holder=True,
                 inside_commit=True, signal_plan=None,
                 split_hdt_timing=None, junction_speed_kmh=40.0,
                 junction_speed_hdt_kmh=None, behavior=None):
        # Behaviour settings that are class attributes (see
        # ``BEHAVIOR_FIELDS``); unknown names and wrong types are errors.
        for name, value in check_behavior(behavior).items():
            setattr(self, name, value)
        if yellow_rule not in ("law", "logit"):
            raise ValueError("yellow_rule must be 'law' or 'logit'")
        self.yellow_rule = yellow_rule
        self.countdown = bool(countdown)
        self.countdown_stops = 0
        self.yellow_forced_go = 0
        if mode not in ("safe", "gama_2025_6_4"):
            raise ValueError("mode must be 'safe' or 'gama_2025_6_4'")
        self.mode = mode
        for flag in (queue_anticipation, dynamic_filtering, reactive_startup,
                     gap_seek, left_rows, through_rows, group_claim, quick_lateral,
                     left_keep_clear, through_rows_wide, claim_withdraw,
                     gap_seek_car, gap_seek_heavy, gap_seek_junction, heading_cone,
                     uturn_creep, uturn_retarget, curve_kinematics_fix,
                     moto_shuffle_standing_only, uturn_creep_claim,
                     yellow_standing_stop, yellow_go_lapse, apart_symmetric,
                     diverge_ring_release, blocked_holder, inside_commit):
            if not isinstance(flag, bool):
                raise ValueError("Driving behavior switches must be booleans")
        # Quick lateral moves (29/11/2026, see MOTO_LATERAL_FLOOR).
        self.quick_lateral = mode == "safe" and quick_lateral
        # Sideways moves inside a heading cone (see MOTO_HEADING_SLOPE).
        self.heading_cone = mode == "safe" and heading_cone
        # Curve kinematics (04/12/2026): connector path scale without the
        # [0.5, 1.6] clamp, local curvature for the speed cap of U-turn and
        # right-turn connectors (CURVE_LOCAL_TURNS), heading cone in physical
        # metres. False: the old behavior bit for bit.
        self.curve_kinematics_fix = mode == "safe" and curve_kinematics_fix
        # A vehicle standing before its line when the yellow starts stops
        # (05/12/2026, see YELLOW_STANDING_SPEED). Off by default (it also
        # stops the standing vehicles that clear on the yellow); False: the old
        # decision bit for bit.
        self.yellow_standing_stop = mode == "safe" and yellow_standing_stop
        # A "go" of the yellow lapses at the opposing green for a vehicle that
        # is past its stop point but still before its line (05/12/2026, see
        # the comment at YELLOW_STANDING_SPEED). False: the old behavior bit
        # for bit.
        self.yellow_go_lapse = mode == "safe" and yellow_go_lapse
        self.yellow_go_lapsed = 0
        # Shuffle of a standing rider only (04/12/2026), see
        # MOTO_SHUFFLE_MAX_SPEED. Off by default: the shuffle at every speed
        # acts as a speed-dependent heading cone that matches field data.
        self.moto_shuffle_standing_only = mode == "safe" and moto_shuffle_standing_only
        self.queue_anticipation = mode == "safe" and queue_anticipation
        self.dynamic_filtering = mode == "safe" and dynamic_filtering
        self.reactive_startup = mode == "safe" and reactive_startup
        self.seed = int(seed)
        # U-turns (29/11/2026): safe mode only, the GAMA model has none (like
        # ``curve_lat_accel``, the share is ignored in GAMA mode; demand rows
        # with a U-turn are rejected there).
        if p_uturn is None:
            p_uturn = DEFAULT_UTURN_RATIO
        p_uturn = float(p_uturn) if mode == "safe" else 0.0
        numeric_parameters = (flow_per_approach, motorbike_ratio, p_left,
                              p_right, green_lvl, green_hdt, all_red, heavy_ratio, p_uturn)
        if (not all(math.isfinite(value) for value in numeric_parameters) or
                flow_per_approach < 0 or not 0 <= motorbike_ratio <= 1 or
                not 0 <= heavy_ratio <= 1 or motorbike_ratio + heavy_ratio > 1 + 1e-12 or
                min(p_left, p_right, p_uturn, green_lvl, green_hdt, all_red) < 0 or
                p_left + p_right + p_uturn > 1 or flow_per_approach / 3600 * DT > 1):
            raise ValueError("Invalid flow, vehicle mix, turn split, or signal timing")
        for name, q in (("uturn_exit_q_moto", uturn_exit_q_moto),
                        ("uturn_exit_q_car", uturn_exit_q_car)):
            if not (isinstance(q, (int, float)) and not isinstance(q, bool)
                    and math.isfinite(q) and 0.0 <= q <= 1.0):
                raise ValueError(f"{name} must be in [0, 1]")
        self.uturn_exit_q = {"motorbike": float(uturn_exit_q_moto),
                             "car": float(uturn_exit_q_car)}
        self.rng = random.Random(seed)
        # Dedicated stream for the U-turn exit lane (30/11/2026): one draw per
        # U-turning vehicle, never from ``self.rng``, so arrivals, turns, kinds
        # and speeds do not depend on the exit ratios (nor on p_uturn = 0).
        self._uturn_exit_rng = random.Random((int(seed) * 2654435761 + 0x5BD1E995) & 0xFFFFFFFFFFFF)
        # Vehicle types first: the lane-level movements below need the number
        # of sublanes each type occupies.
        self.vehicle_params = {kind: dict(values)
                               for kind, values in DEFAULT_VEHICLE_PARAMS.items()}
        for kind, values in (vehicle_params or {}).items():
            if kind not in self.vehicle_params:
                raise ValueError(f"unknown vehicle type {kind!r}")
            unknown = set(values) - set(self.vehicle_params[kind]) - OPTIONAL_VEHICLE_PARAMS
            if unknown:
                raise ValueError(f"unknown vehicle parameters {sorted(unknown)}")
            if any(not math.isfinite(float(v)) or float(v) <= 0 for v in values.values()):
                raise ValueError("vehicle parameters must be positive")
            self.vehicle_params[kind].update({k: float(v) for k, v in values.items()})
        self._occupied = {kind: occupied_sublanes(self.vehicle_params[kind]["width"])
                          for kind in VEHICLE_KINDS}
        # Lane movement ids and several behaviour rules identify the type by
        # its sublane count, so the three types must keep distinct counts.
        if not (self._occupied["motorbike"] == 1 < self._occupied["car"]
                < self._occupied["heavy"]):
            raise ValueError(
                "vehicle widths must give 1 sublane for motorbikes and more "
                "sublanes for cars than for motorbikes, for heavy vehicles than for cars")
        self._half_width_by_occupied = {
            self._occupied[kind]: self.vehicle_params[kind]["width"] / 2.0
            for kind in VEHICLE_KINDS}
        self.roads = road_lengths(roads_path)
        self._geometry_roads = {}
        source = json.loads(Path(roads_path).read_text(encoding="utf-8"))
        if mode == "safe":
            if self.smooth_connectors:
                source = smooth_connector_lines(source)
            source = align_connector_starts(source, self.smooth_connectors)
            for feature in source["features"]:
                points = feature["geometry"]["coordinates"]
                self.roads[feature["properties"]["id"]]["length"] = sum(
                    math.dist(a[:2], b[:2]) for a, b in zip(points, points[1:]))
        for feature in source["features"]:
            props = feature["properties"]
            self._geometry_roads[props["id"]] = GeometryRoad(
                feature["geometry"]["coordinates"], props["num_lanes"])
        self._set_brt_exit_limits()
        source_key = hashlib.sha256(
            json.dumps(source, sort_keys=True, separators=(",", ":")).encode("utf-8")
        ).digest()
        base_conflicts = _BASE_CONFLICT_CACHE.get(source_key)
        if base_conflicts is None:
            base_conflicts = ConflictMap.from_geojson(source)
            if len(_BASE_CONFLICT_CACHE) >= 8:
                _BASE_CONFLICT_CACHE.clear()
            _BASE_CONFLICT_CACHE[source_key] = base_conflicts
        self._lane_movement_defs = {}
        for movement in base_conflicts.movements.values():
            road = self._geometry_roads[movement.id]
            for kind in VEHICLE_KINDS:
                occupied = self._occupied[kind]
                for lane in range(max(0, self._lane_count(movement.id, kind) - occupied + 1)):
                    shift = (lane + (occupied - 1) / 2.0) * SUBLANE_WIDTH
                    count = max(1, math.ceil(road.length / 5.0))
                    points = tuple((road.pose(road.length * i / count, shift).x,
                                    road.pose(road.length * i / count, shift).y)
                                   for i in range(count + 1))
                    lengths = [0.0]
                    for a, b in zip(points, points[1:]):
                        lengths.append(lengths[-1] + math.dist(a, b))
                    lane_id = f"{movement.id}@{lane}:{occupied}"
                    self._lane_movement_defs[lane_id] = Movement(
                        lane_id, movement.arm, movement.to_arm, movement.turn,
                        points, tuple(lengths))
        self._conflict_map = base_conflicts
        self._axle_cache = {}
        self.heavy_turns_rerouted = 0
        # Right-turn connector sublane a heavy vehicle drives (front axle):
        # the curb-most one whose tightest radius allows its minimum
        # turning radius; None when no sublane does (the turn is then
        # rerouted, see ``_create_vehicle``).
        self._heavy_right_lane = {}
        heavy = self.vehicle_params["heavy"]
        heavy_occupied = self._occupied["heavy"]
        for road_id, road in self.roads.items():
            if road.get("kind") != "connector" or road.get("turn") != "right":
                continue
            lane = None
            for candidate in range(max(0, road["num_lanes"] - heavy_occupied + 1)):
                shift = (candidate + (heavy_occupied - 1) / 2.0) * SUBLANE_WIDTH
                if self._path_min_radius(road_id, shift) >= heavy["min_turn_radius"] - 0.05:
                    lane = candidate
                    break
            self._heavy_right_lane[road_id] = lane
        # U-turns (29/11/2026, random exit lane 30/11/2026): exit options of each
        # vehicle type, {(arm, occupied sublanes): [option, ...]} ordered from the
        # nearest exit (e = j + k, sublanes from the median). A connector
        # {arm}_{arm}_k{k} exists for each k used; a type starting at sublane j
        # (counted from the median, within the three median-side positions of the
        # left-turn corridor) on connector k exits at e = j + k.
        # A car has no minimum-turning-radius gate (06/12/2026): its exits are
        # the central lane pool (``uturn_car_exit_pool``) and are drawn
        # uniformly. The pair centred on the outgoing road and one pair either
        # side are allowed, except pairs that touch the two innermost or two
        # outermost sublanes, which stay for motorbikes. The smallest j comes
        # from UTURN_CAR_MIN_START; the connector path's measured curvature
        # still caps the speed.
        # Motorbikes keep the geometric exit draw over e = 0.. and are not
        # filtered by radius. No option: the type does not U-turn on that arm;
        # heavy vehicles never do (``_create_vehicle``). Built from the
        # connectors present, so it works from the GeoJSON alone.
        self._uturn_options = {}
        self.uturns_rerouted = 0
        self.uturn_exit_counts = {}
        for arm in ARMS:
            incoming = self.roads[f"{arm}_in"]
            outgoing = self.roads[f"{arm}_out"]
            for kind in ("motorbike", "car"):
                n_in = traffic_sublanes(incoming, kind)
                n_out = traffic_sublanes(outgoing, kind)
                reserved_in = incoming.get("physical_num_lanes", n_in) - n_in
                reserved_out = outgoing.get("physical_num_lanes", n_out) - n_out
                occupied = self._occupied[kind]
                radius = self.vehicle_params[kind].get("min_turn_radius", 0.0)
                found = []
                j_min = UTURN_CAR_MIN_START.get(arm, 0) if kind == "car" else 0
                exits = (uturn_car_exit_pool(n_out, occupied)
                         if kind == "car" else range(n_out))
                if kind == "car" and reserved_in and reserved_out and self.uturn_inner_lane:
                    # The sublanes of the BRT lane already keep it off the median.
                    j_min = max(0, j_min - reserved_in)
                    exits = range(LANE_SUBLANES - occupied + 1)
                for e in exits:
                    for j in range(j_min, 3):
                        # j and e count from the inner edge of the mixed-
                        # traffic corridor; the curve catalogue uses the
                        # unchanged physical median.
                        k = (e + reserved_out) - (j + reserved_in)
                        road_id = uturn_connector_id(arm, k)
                        road = self.roads.get(road_id) if k >= 0 else None
                        if road is None or road.get("turn") != "uturn":
                            continue
                        full = self._geometry_roads[road_id].num_lanes
                        conn_lane = full - occupied - j - reserved_in
                        if not 0 <= conn_lane <= traffic_sublanes(road, kind) - occupied:
                            continue
                        shift = (conn_lane + (occupied - 1) / 2.0) * SUBLANE_WIDTH
                        if (kind == "car" or radius <= 0.0 or
                                self._path_min_radius(road_id, shift) >= radius - 0.05):
                            found.append({"e": e, "j": j, "k": k, "road": road_id,
                                          "conn_lane": conn_lane,
                                          "lane": n_in - occupied - j})
                            break
                if found:
                    found = [o for o in found if o["e"] <= found[0]["e"] + UTURN_DELTA_MAX]
                    self._uturn_options[arm, occupied] = found
        # Retarget ladders (04/12/2026, MO_HINH_QUAY_DAU.md 4.5): per (arm, type)
        # and start sublane j0 (counted from the median), the options a vehicle
        # starting there can be set to, farthest exit first. ``_uturn_options``
        # (the draw of the wanted exit e*) is NOT changed: its entries are the
        # ladder's first rungs. Further rungs: the nearer exits of the same start
        # on connectors k' < k (motorbikes and cars alike, already in the table
        # above), then the swing connectors ``{arm}_{arm}_k{k}_s{delta}`` of the
        # layout (cars only). A swing connector is a 2-sublane road made for one
        # start sublane (road property ``j0``) whose car sits in its only lane
        # and exits at e = j0 + delta + k (``swing`` = delta); it is kept only
        # when nearer than every rung with a smaller delta. Cars have no
        # minimum turning radius (06/12/2026), so a swing connector is never
        # dropped for being tight; its measured curvature still caps speed.
        self._uturn_ladders = {}
        self._uturn_lookup = {}
        for (arm, occupied), found in self._uturn_options.items():
            incoming = self.roads[f"{arm}_in"]
            outgoing = self.roads[f"{arm}_out"]
            reserved_in = incoming.get("brt_sublanes", 0)
            reserved_out = outgoing.get("brt_sublanes", 0)
            ladders = {}
            for option in found:
                ladders.setdefault(option["j"], []).append(option)
            swings = sorted((road for road in self.roads.values()
                             if road.get("kind") == "connector" and road.get("turn") == "uturn"
                             and road.get("arm") == arm and road.get("swing", 0) > 0),
                            key=lambda road: (road["swing"], road["id"]))
            for road in (swings if occupied == self._occupied["car"] else ()):
                delta, physical_j = int(road["swing"]), int(road["j0"])
                j0 = physical_j - reserved_in
                rungs = ladders.get(j0)
                conn_lane = self._geometry_roads[road["id"]].num_lanes - occupied
                e = physical_j + delta + int(road["k"]) - reserved_out
                if (rungs is None or not 0 <= conn_lane <= road["num_lanes"] - occupied
                        or not 0 <= e <= outgoing["num_lanes"] - occupied
                        or e >= min(o["e"] for o in rungs)):
                    continue
                rungs.append({"e": e, "j": j0, "k": int(road["k"]), "road": road["id"],
                              "conn_lane": conn_lane, "swing": delta,
                              "lane": incoming["num_lanes"] - occupied - j0})
            for rungs in ladders.values():
                rungs.sort(key=lambda o: -o["e"])
            self._uturn_ladders[arm, occupied] = ladders
            self._uturn_lookup[arm, occupied] = [o for rungs in ladders.values() for o in rungs]
        self._lane_conflict_pair_cache = {}
        self._conflict_engine = ConflictEngine(
            self._conflict_map, left_wait_priority_after=10.0)
        self._junction_grants = set()
        self._road_index = None
        self._exited_this_tick = []
        # Upper bounds used to size index windows (updated on creation).
        self._max_vehicle_length = LIGHT_VEHICLE_LENGTH
        self._max_vehicle_gap = 1.0
        # Junction conflict model (safe mode only): "reservation" keeps the
        # time-window ConflictEngine; "negotiation" uses the SUMO-style
        # negotiation with forcing/group crossing in junction_negotiation.py.
        if junction_model not in ("reservation", "negotiation"):
            raise ValueError("junction_model must be 'reservation' or 'negotiation'")
        self.junction_model = junction_model
        self._junction_stop = {}
        self._negotiation = None
        if junction_model == "negotiation":
            self._negotiation = SimulatorAdapter(self, negotiation_params)
            if not LATERAL_FORWARD_TIE:
                self._negotiation.filter_min_speed = 0.0
            # Rows of riders waiting in the junction (28/11/2026). The switches
            # turn off what ``negotiation_params`` would otherwise allow.
            if not left_rows:
                self._negotiation.negotiator.p.left_row_width = 0
            if not through_rows:
                self._negotiation.negotiator.p.through_rows = False
            if not group_claim:
                self._negotiation.negotiator.p.group_claim_window = 0.0
            # 30/11/2026: a stopping stream keeps a crossing left group's
            # paths clear; through riders held inside the junction spread out
            # to the kerb; a standing left turner gives up claims it cannot
            # use (no stand-off with the through vehicle it pinned).
            if not left_keep_clear:
                self._negotiation.negotiator.p.left_keep_clear = False
            if not through_rows_wide:
                self._negotiation.negotiator.p.through_rows_wide = False
            if not claim_withdraw:
                self._negotiation.negotiator.p.claim_withdraw_after = -1.0
            # 04/12/2026: U-turn phase 2 creeps between hold positions and
            # encroaches on the opposing stream after a short wait, instead of
            # the stop-line wait line and the whole-path rule
            # (MO_HINH_QUAY_DAU.md 11.3, KE_HOACH_QUAY_DAU.md item 1).
            if not uturn_creep:
                self._negotiation.negotiator.p.uturn_creep = False
            # 04/12/2026: a U-turner held at its first hold point on green
            # moves to the next option nearer the median (swing connectors for
            # cars) and steers back to its wanted exit lane on the exit road
            # (MO_HINH_QUAY_DAU.md 4.5). Needs the creeping rule. Off by
            # default (04/12/2026); the keyword decides, whatever
            # ``negotiation_params`` says.
            self._negotiation.negotiator.p.uturn_retarget = bool(uturn_retarget)
            # 05/12/2026: a creeping U-turner takes the zones one by one on
            # green, creeps at ``uturn_creep_speed`` and claims the lane from
            # a through vehicle or right turner that can still stop
            # (NegotiationParams.uturn_creep_claim). Needs the creeping rule.
            # On by default since 05/12/2026 (the owner's choice, see
            # sim_config.DEFAULT_CONFIG); the keyword decides, whatever
            # ``negotiation_params`` says. The class attribute stays False:
            # pickled workers predate the switch.
            self._negotiation.negotiator.p.uturn_creep_claim = bool(uturn_creep_claim)
            # 07/12/2026 (round 8, seed 6): ``apart_in_plane`` independent of the
            # order of its arguments, and a wait ring through a diverge hold
            # released after ``squeeze_after`` s
            # (``NegotiationParams.apart_symmetric``, ``diverge_ring_release``).
            # On by default; the keywords decide, whatever
            # ``negotiation_params`` says.
            self._negotiation.negotiator.p.apart_symmetric = bool(apart_symmetric)
            self._negotiation.negotiator.p.diverge_ring_release = bool(diverge_ring_release)
            # 07/12/2026 (round 9, seed 6 case 2): the order of a pair no longer favours a
            # vehicle that is blocked now over one that can go, and a minor standing
            # inside a through vehicle's zone is committed
            # (``NegotiationParams.blocked_holder``, ``inside_commit``). On by default;
            # the keywords decide, whatever ``negotiation_params`` says.
            self._negotiation.negotiator.p.blocked_holder = bool(blocked_holder)
            self._negotiation.negotiator.p.inside_commit = bool(inside_commit)
        self.uturn_retarget = bool(uturn_retarget and uturn_creep and
                                   junction_model == "negotiation" and mode == "safe")
        self.uturn_creep_claim = bool(uturn_creep_claim and uturn_creep and
                                      junction_model == "negotiation" and mode == "safe")
        # Round 8 (07/12/2026): the two negotiation switches, as the
        # negotiator got them (negotiation model only).
        self.apart_symmetric = bool(apart_symmetric and junction_model == "negotiation")
        self.diverge_ring_release = bool(diverge_ring_release and
                                         junction_model == "negotiation")
        # Round 9 (07/12/2026): the two further negotiation switches, as the
        # negotiator got them (negotiation model only).
        self.blocked_holder = bool(blocked_holder and junction_model == "negotiation")
        self.inside_commit = bool(inside_commit and junction_model == "negotiation")
        self._creep_caps = {}
        self.flow_per_approach = flow_per_approach
        self.motorbike_ratio = motorbike_ratio
        self.heavy_ratio = heavy_ratio
        self.p_left = p_left
        self.p_right = p_right
        self.p_uturn = p_uturn
        self.green_lvl = green_lvl
        self.green_hdt = green_hdt
        self.all_red = all_red
        if signal_plan is None:
            if (self.mode != "safe" or train_mode or
                    green_lvl != FIXED_GREEN_LVL or green_hdt != FIXED_GREEN_HDT):
                signal_plan = "two_phase"
            else:
                signal_plan = "split_hdt"
        if signal_plan not in ("two_phase", "split_hdt"):
            raise ValueError("signal_plan must be 'two_phase' or 'split_hdt'")
        if signal_plan == "split_hdt" and (train_mode or self.mode != "safe"):
            raise ValueError("signal_plan='split_hdt' is only supported in fixed safe mode")
        self.signal_plan = signal_plan
        timing = (DEFAULT_SPLIT_HDT_TIMING if split_hdt_timing is None
                  else tuple(float(x) for x in split_hdt_timing))
        if len(timing) != 4 or not all(math.isfinite(x) and x > 0 for x in timing):
            raise ValueError("split_hdt_timing must be four positive finite durations")
        self._split_timing = timing
        # Speed limit inside the junction box (17/12/2026; before, a fixed
        # 40 km/h). The Hanoi video shows riders crossing the box at about
        # 20 km/h on both axes; ``mo_phong/calibrate_field.py`` fits it.
        if (isinstance(junction_speed_kmh, bool) or
                not isinstance(junction_speed_kmh, (int, float)) or
                not math.isfinite(junction_speed_kmh) or junction_speed_kmh <= 0):
            raise ValueError("junction_speed_kmh must be a positive number")
        self.junction_speed = float(junction_speed_kmh) / 3.6
        # Optional box speed limit for vehicles entering from the Hoang Dao
        # Thuy arms (NW, SE); None = the same limit as Le Van Luong.
        if junction_speed_hdt_kmh is not None and (
                isinstance(junction_speed_hdt_kmh, bool) or
                not isinstance(junction_speed_hdt_kmh, (int, float)) or
                not math.isfinite(junction_speed_hdt_kmh) or junction_speed_hdt_kmh <= 0):
            raise ValueError("junction_speed_hdt_kmh must be None or a positive number")
        self.junction_speed_hdt = (None if junction_speed_hdt_kmh is None
                                   else float(junction_speed_hdt_kmh) / 3.6)
        # Yellow interval (s), carved from the end of each green so the cycle
        # length and green onsets are unchanged; defaults to the fixed 4 s plan.
        yellow = float(yellow)
        if (not math.isfinite(yellow) or yellow < 0 or
                yellow > min(green_lvl, green_hdt) + 1e-9):
            raise ValueError("yellow must be within [0, min(green_lvl, green_hdt)]")
        self._yellow = yellow
        self.yellow_phase = None
        self._yellow_from = None
        self._yellow_epoch = 0
        self._last_yellow = None
        self.yellow_ticks_left = 0
        self.entries_during_yellow = 0
        self.entries_during_red = 0
        self.permitted_right_on_red_entries = 0
        self.cycle = 0
        self.phase = "LVL"
        self.vehicles = []
        self._next_creation_id = 0
        self.startup_params = dict(startup_params or {})
        if self.mode == "safe":
            self._startup_schedulers = {
                arm: SafeStartupScheduler(
                    seed=self.seed, **{"clearance": self.standstill_clearance,
                                       **self.startup_params})
                for arm in ARMS
            }
            # The simulation starts in LVL, so NE/SW have no red-to-green
            # startup event at cycle 1. Mark those schedulers green now; after
            # their first red phase, normal onset snapshots apply.
            for arm in ("NE", "SW"):
                self._startup_schedulers[arm].update(0.0, True, ())
        self.created = self.passed = 0
        self.front_row_max = {arm: 0 for arm in ARMS}
        self.queue_time_integral = 0.0
        self.system_time_integral = 0.0
        self.weighted_delay_integral = 0.0
        self.road_safety_corrections = 0
        self.max_road_safety_correction = 0.0
        self.largest_road_safety_event = None
        self.green_ticks = 0
        # Train mode: a phase must have shown green for ``min_green`` seconds
        # before the policy may leave it (see ``action_mask``).
        min_green = float(min_green)
        jam_timeout = float(jam_timeout)
        if not math.isfinite(min_green) or min_green < 0 or math.isnan(jam_timeout) or jam_timeout < 0:
            raise ValueError("min_green and jam_timeout must be non-negative")
        self.min_green = min_green
        self._min_green_ticks = int(round(min_green / DT))
        # Safety net (cf. SUMO time-to-teleport): a vehicle standing inside
        # the junction for longer than this is removed and counted. 0 or inf
        # disables it. It must stay at zero in a healthy run.
        self.jam_timeout = jam_timeout
        self.jam_removed = 0
        # Kinematic limits (safe mode). ``curve_lat_accel`` caps the lateral
        # acceleration on curved connector paths (v <= sqrt(a_lat * R)) with
        # anticipatory braking at ``curve_decel`` before the curve; 0 turns
        # the limit off. ``max_decel`` is the emergency braking bound of the
        # car-following law; position guards that need more than this are
        # counted in ``hard_brake_events`` instead of being hidden.
        for name, value in (("curve_lat_accel", curve_lat_accel),
                            ("curve_decel", curve_decel), ("max_decel", max_decel)):
            if not math.isfinite(float(value)) or float(value) < 0:
                raise ValueError(f"{name} must be a non-negative number")
        if float(curve_decel) <= 0 or float(max_decel) <= 0:
            raise ValueError("curve_decel and max_decel must be positive")
        self.curve_lat_accel = float(curve_lat_accel) if self.mode == "safe" else 0.0
        self.curve_decel = float(curve_decel)
        self.max_decel = float(max_decel)
        self._curve_profiles = {}
        self._curve_entry = {}
        self.hard_brake_events = 0
        # Body guard (26/11/2026): moves of this tick shortened so that no two
        # body footprints overlap; ``body_guard_unresolved`` counts contacts it
        # could not undo (must stay 0).
        self.body_guard_moves = 0
        self.body_guard_unresolved = 0
        self.body_guard_aborts = 0
        self.body_guard_nudges = 0
        self.body_guard_yields = 0
        self.body_guard_near_start = 0
        self.body_guard_fallbacks = 0
        self._fallback_timers = {}
        self.body_guard_teleports = 0
        guard_teleport = float(guard_teleport)
        if math.isnan(guard_teleport) or guard_teleport < 0:
            raise ValueError("guard_teleport must be non-negative")
        self.guard_teleport = guard_teleport or math.inf
        # Knot escape (28/11/2026). A vehicle standing on its connector for
        # ``knot_after`` s with the body of another standing vehicle right in
        # front of it steers sideways around it when a small offset opens
        # its path (riders and drivers inside a locked box do exactly this).
        # Without it a ring of bodies standing in each other's paths (seed
        # 42000406, x1.3: 1524 nose to nose with 1540) never resolves and
        # ends in the jam safety net. 0 disables it.
        knot_after = float(knot_after)
        if math.isnan(knot_after) or knot_after < 0:
            raise ValueError("knot_after must be non-negative")
        self.knot_after = knot_after
        self.knot_escapes = 0
        self.left_inward_moves = 0
        # Gap seeking in approach queues (see GAP_SEEK_SPEED); moves started.
        self.gap_seek = mode == "safe" and gap_seek
        self.gap_seek_moves = 0
        self.four_wheel_gap = GapSeeking(mode == "safe" and gap_seek_car,
                                        mode == "safe" and gap_seek_heavy, lateral_params,
                                        mode == "safe" and gap_seek_junction)
        # Trucks that gave up their corridor merge at the stop line
        # (see ``_move``); creation ids, kept while on the approach.
        self._merge_given_up = set()
        self.merges_given_up = 0
        self._knot_cooldown = {}
        # End-of-tick state per vehicle for the displacement-based standstill
        # clock (``Vehicle.junction_standstill``).
        self._still_ref = {}
        self.removed_this_tick = {}
        # Lateral kinematics (29/11/2026): ticks in which a vehicle standing
        # half-way through a lateral move for LATERAL_FALLBACK_AFTER s moved
        # sideways anyway; time each such vehicle has stood (s).
        self.lateral_fallback_moves = 0
        self._lateral_stall = {}
        self._body_guard_waits = {}
        self._body_guard_blockers = {}
        self._leader_by_vid = {}
        self._body_guard_timers = {}
        # Pairs found frozen against each other: checked at 0,1 mm (s left).
        self._tight_pairs = {}
        # Body polygons memoised for the body guards of one tick (_body_entry).
        self._body_memo = None
        # Corner reach of two-axle bodies by body state (_update_body_sweep).
        self._sweep_memo = {}
        self.body_guard_tight = 0
        self.masked_actions = 0
        self.train_mode = bool(train_mode)
        self.dqn_waiting_action = False
        self.dqn_action = -1
        self.next_decision_in_cycles = 50
        self.red_ticks_left = 0
        self.pending_phase = "LVL"
        self._phase_change_pending = False
        self._init_extension_control(signal_control, max_green, ext_step,
                                     countdown_lock, decision_lead)
        self._init_observation_zone(observation_zone)
        self._rows = []
        self._cursor = 0
        self._replay = demand_file is not None
        if self._replay:
            with Path(demand_file).open(newline="", encoding="utf-8") as stream:
                for raw in csv.reader(stream):
                    if raw:
                        if len(raw) != 6:
                            raise ValueError(f"Invalid demand row: {raw}")
                        row = (int(raw[0]), int(raw[1]), int(raw[2]),
                               float(raw[3]), int(raw[4]), int(raw[5]))
                        if (row[0] < 1 or not 0 <= row[1] < 4 or
                                not 0 <= row[2] < len(VEHICLE_KINDS) or
                                not math.isfinite(row[3]) or row[3] <= 0 or
                                not 0 <= row[4] <= 3 or
                                (row[4] == 3 and self.mode != "safe")):
                            raise ValueError(f"Invalid demand row: {raw}")
                        kind = VEHICLE_KINDS[row[2]]
                        occupied = self._occupied[kind]
                        incoming = self.roads[f"{ARMS[row[1]]}_in"]
                        try:
                            self._regular_spawn_lane(incoming, occupied, row[5], kind)
                        except ValueError as exc:
                            raise ValueError(f"Invalid demand lane: {raw}") from exc
                        self._rows.append(row)
            keys = [(row[0], row[1]) for row in self._rows]
            if any(left > right for left, right in zip(keys, keys[1:])):
                raise ValueError("Demand rows must be ordered by cycle and arm")

    def _phase(self, cycle=None):
        return self._signal(cycle)[0]

    _SPLIT_HEAD_CODES = {"LVL": 0, "NW_T": 1, "NW_L": 2, "SE": 3}

    def _split_layout(self):
        g_lvl, g_nw_t, g_nw_l, g_se = self._split_timing
        y = getattr(self, "_yellow", 0.0)
        ar = self.all_red
        hdt_start = g_lvl + y + ar
        u_se_start = g_nw_t + y
        hdt_end = max(g_nw_l + y, u_se_start + g_se + y)
        length = hdt_start + hdt_end + ar
        return g_lvl, g_nw_t, g_nw_l, g_se, y, ar, hdt_start, u_se_start, hdt_end, length

    def _signal_head_id(self, arm, maneuver):
        if getattr(self, "signal_plan", "two_phase") != "split_hdt" or self.train_mode:
            return "LVL" if arm in ("NE", "SW") else "HDT"
        if arm in ("NE", "SW"):
            return "LVL"
        if arm == "SE":
            return "SE"
        return "NW_T" if maneuver == "through" else "NW_L"

    def _head_cycle_time(self, head, cycle=None):
        """``_head_cycle_time_now``, remembered for the plan and the ticks asked about."""
        if cycle is None:
            cycle = self.cycle
        plan = (self._split_timing, getattr(self, "_yellow", 0.0), self.all_red)
        memo = self.__dict__.get("_head_memo")
        if memo is None or memo[0] != plan or len(memo[1]) > 4096:
            memo = self._head_memo = (plan, {})
        key = (head, cycle)
        found = memo[1].get(key)
        if found is None:
            found = memo[1][key] = self._head_cycle_time_now(head, cycle)
        return found

    def _head_cycle_time_now(self, head, cycle):
        (g_lvl, g_nw_t, g_nw_l, g_se, y, ar,
         hdt_start, u_se_start, hdt_end, length) = self._split_layout()
        if head == "LVL":
            g0, g1, y1 = 0.0, g_lvl, g_lvl + y
        elif head == "NW_T":
            g0, g1, y1 = hdt_start, hdt_start + g_nw_t, hdt_start + g_nw_t + y
        elif head == "NW_L":
            g0, g1, y1 = hdt_start, hdt_start + g_nw_l, hdt_start + g_nw_l + y
        else:
            g0 = hdt_start + u_se_start
            g1 = g0 + g_se
            y1 = g1 + y
        length_ticks = max(1, int(round(length / DT)))
        t_ticks = max(0, cycle - 1)
        cyc_idx = t_ticks // length_ticks
        t = (t_ticks % length_ticks) * DT
        return cyc_idx, t, g0, g1, y1, length, ar, hdt_start, hdt_end

    def _head_state(self, head, cycle=None):
        _, t, g0, g1, y1, _, _, _, _ = self._head_cycle_time(head, cycle)
        if g0 - 1e-9 <= t < g1 - 1e-9:
            return "green"
        if g1 - 1e-9 <= t < y1 - 1e-9:
            return "yellow"
        return "red"

    def _movement_is_green(self, arm, maneuver, cycle=None):
        if getattr(self, "signal_plan", "two_phase") != "split_hdt" or self.train_mode:
            if cycle is None:
                return self._arm_is_green(arm)
            return self._arm_in_phase(arm, self._phase(cycle))
        head = self._signal_head_id(arm, maneuver)
        return self._head_state(head, cycle) == "green"

    def _movement_is_yellow(self, arm, maneuver, cycle=None):
        if getattr(self, "signal_plan", "two_phase") != "split_hdt" or self.train_mode:
            if cycle is None:
                return self._arm_is_yellow(arm)
            return self._arm_in_phase(arm, self._signal(cycle)[1])
        head = self._signal_head_id(arm, maneuver)
        return self._head_state(head, cycle) == "yellow"

    def _movement_countdown_epoch(self, arm, maneuver):
        if getattr(self, "signal_plan", "two_phase") != "split_hdt" or self.train_mode:
            return self._yellow_epoch
        head = self._signal_head_id(arm, maneuver)
        cyc_idx = self._head_cycle_time(head)[0]
        return (cyc_idx * 4 + self._SPLIT_HEAD_CODES[head]) * 2

    def _movement_yellow_epoch(self, arm, maneuver):
        if getattr(self, "signal_plan", "two_phase") != "split_hdt" or self.train_mode:
            return self._yellow_epoch
        head = self._signal_head_id(arm, maneuver)
        cyc_idx = self._head_cycle_time(head)[0]
        return (cyc_idx * 4 + self._SPLIT_HEAD_CODES[head]) * 2 + 1

    def _movement_in_post_yellow_all_red(self, arm, maneuver):
        if getattr(self, "signal_plan", "two_phase") != "split_hdt" or self.train_mode:
            return (self.phase == "none" and self._last_yellow is not None and
                    self._arm_in_phase(arm, self._last_yellow))
        head = self._signal_head_id(arm, maneuver)
        _, t, _, _, y1, length, ar, hdt_start, hdt_end = self._head_cycle_time(head)
        if ar <= 0.0:
            return False
        if head == "LVL":
            return y1 - 1e-9 <= t < hdt_start - 1e-9
        if y1 >= hdt_start + hdt_end - 1e-9:
            return hdt_start + hdt_end - 1e-9 <= t < length - 1e-9
        return False

    def signal_snapshot(self):
        """Per-arm movement signal colors and remaining seconds for observers."""
        out = {}
        if getattr(self, "signal_plan", "two_phase") != "split_hdt" or self.train_mode:
            rem = round(self._phase_remaining(), 2)
            for arm in ARMS:
                if self._arm_is_green(arm):
                    st = "green"
                elif self._arm_is_yellow(arm):
                    st = "yellow"
                else:
                    st = "red"
                out[arm] = {
                    "through": st,
                    "left": st,
                    "uturn": st,
                    "remaining_sec": rem if st in ("green", "yellow") else 0.0,
                }
            return out
        for arm in ARMS:
            info = {}
            rems = []
            for mv in ("through", "left", "uturn"):
                head = self._signal_head_id(arm, mv)
                _, t, g0, g1, y1, _, _, _, _ = self._head_cycle_time(head)
                if g0 - 1e-9 <= t < g1 - 1e-9:
                    st, r = "green", max(0.0, g1 - t)
                elif g1 - 1e-9 <= t < y1 - 1e-9:
                    st, r = "yellow", max(0.0, y1 - t)
                else:
                    st, r = "red", 0.0
                info[mv] = st
                if r > 0.0:
                    rems.append(round(r, 2))
            if arm == "NW":
                _, t_nw, g0_t, g1_t, y1_t, _, _, _, _ = self._head_cycle_time("NW_T")
                _, _, g0_l, g1_l, y1_l, _, _, _, _ = self._head_cycle_time("NW_L")
                info["through_remaining_sec"] = round(
                    max(0.0, (g1_t - t_nw) if t_nw < g1_t - 1e-9 else (y1_t - t_nw)), 2
                ) if g0_t - 1e-9 <= t_nw < y1_t - 1e-9 else 0.0
                info["left_remaining_sec"] = round(
                    max(0.0, (g1_l - t_nw) if t_nw < g1_l - 1e-9 else (y1_l - t_nw)), 2
                ) if g0_l - 1e-9 <= t_nw < y1_l - 1e-9 else 0.0
                info["remaining_sec"] = max(info["through_remaining_sec"], info["left_remaining_sec"])
            else:
                info["remaining_sec"] = rems[0] if rems else 0.0
            out[arm] = info
        return out

    def _signal(self, cycle=None):
        """(phase, yellow_of) of the fixed plan.

        ``phase`` is "LVL"/"HDT" while green and "none" otherwise (yellow and
        all-red), so code reading ``phase`` keeps its old meaning;
        ``yellow_of`` names the phase whose yellow is showing.
        """
        # GAMA's ``time`` at cycle n is (n - 1) * step inside the reflex.
        cycle = self.cycle if cycle is None else cycle
        if getattr(self, "signal_plan", "two_phase") == "split_hdt" and not self.train_mode:
            (g_lvl, g_nw_t, g_nw_l, g_se, y, ar,
             hdt_start, u_se_start, hdt_end, length) = self._split_layout()
            length_ticks = max(1, int(round(length / DT)))
            t = (max(0, cycle - 1) % length_ticks) * DT
            if t < g_lvl - 1e-9:
                return "LVL", None
            if t < g_lvl + y - 1e-9:
                return "none", "LVL"
            if t < hdt_start - 1e-9:
                return "none", None
            hdt_green_end = hdt_start + max(g_nw_l, u_se_start + g_se)
            if t < hdt_green_end - 1e-9:
                return "HDT", None
            if t < hdt_start + hdt_end - 1e-9:
                return "none", "HDT"
            return "none", None
        t = max(0, cycle - 1) * DT
        length = self.green_lvl + self.green_hdt + 2 * self.all_red
        if length <= 0:
            return "none", None
        t %= length
        yellow = getattr(self, "_yellow", 0.0)
        if t < self.green_lvl - yellow:
            return "LVL", None
        if t < self.green_lvl:
            return "none", "LVL"
        if t < self.green_lvl + self.all_red:
            return "none", None
        if t < self.green_lvl + self.all_red + self.green_hdt - yellow:
            return "HDT", None
        if t < self.green_lvl + self.all_red + self.green_hdt:
            return "none", "HDT"
        return "none", None

    # ------------------------------------------------------------------
    # Extension control (``signal_control="extend"``, train mode only).
    #
    # Each green starts with ``min_green`` seconds planned. The policy is
    # asked when the red countdown of the waiting axis (green left + yellow
    # + all-red) is ``countdown_lock + decision_lead`` seconds: choosing the
    # running phase adds ``ext_step`` seconds, choosing the other phase
    # commits the switch. With the red countdown at ``countdown_lock`` or
    # less the end of green never moves (hard rule), so a countdown shown
    # from then on is always truthful. Lock 8 s, lead 1 s, yellow 4 s and no
    # all-red give the decision at 5 s of green left, as in
    # reports/countdown/bao_cao.md. A green that cannot be extended without
    # exceeding ``max_green`` is locked without asking (no forced decision).
    # Greens therefore last min_green + k * ext_step <= max_green seconds.
    # ------------------------------------------------------------------
    def _init_extension_control(self, signal_control, max_green, ext_step,
                                countdown_lock, decision_lead):
        if signal_control not in ("phase", "extend"):
            raise ValueError("signal_control must be 'phase' or 'extend'")
        self.signal_control = signal_control
        self.max_green = float(max_green)
        self.ext_step = float(ext_step)
        self.countdown_lock = float(countdown_lock)
        self.decision_lead = float(decision_lead)
        self.planned_green_ticks = 0
        self.signal_locked = False
        self.extensions = 0
        self.extension_decisions = 0
        self.auto_locks = 0
        self.unanswered_decisions = 0
        self.last_green_seconds = {"LVL": 0.0, "HDT": 0.0}
        self.green_log = []
        if signal_control != "extend":
            return

        def ticks(seconds, name):
            value = float(seconds)
            n = int(round(value / DT))
            if not math.isfinite(value) or value < 0 or abs(n * DT - value) > 1e-6:
                raise ValueError(f"{name} must be a non-negative multiple of {DT} s")
            return n

        self._max_green_ticks = ticks(max_green, "max_green")
        self._ext_ticks = ticks(ext_step, "ext_step")
        self._lock_ticks = ticks(countdown_lock, "countdown_lock")
        lead_ticks = ticks(decision_lead, "decision_lead")
        clearance = ticks(self._yellow, "yellow") + ticks(self.all_red, "all_red")
        # Green left (ticks) at a decision.
        self._decide_green_left = self._lock_ticks + lead_ticks - clearance
        if self._ext_ticks <= 0 or lead_ticks <= 0:
            raise ValueError("ext_step and decision_lead must be positive")
        if self._decide_green_left <= 0:
            raise ValueError("countdown_lock + decision_lead must exceed yellow + all_red")
        if self._min_green_ticks <= self._decide_green_left:
            raise ValueError("min_green must exceed the green left at a decision "
                             f"({self._decide_green_left * DT:g} s)")
        if self._max_green_ticks < self._min_green_ticks:
            raise ValueError("max_green must be >= min_green")
        self.planned_green_ticks = self._min_green_ticks
        # The first green starts at cycle 1: first decision at this cycle.
        self.next_decision_in_cycles = self._min_green_ticks - self._decide_green_left

    def _extend_decision_due(self):
        return (self.phase in ("LVL", "HDT") and not self.signal_locked and
                self.planned_green_ticks - self.green_ticks == self._decide_green_left)

    def _ticks_to_next_extend_decision(self):
        """Exact ticks until the next decision tick (>= 1)."""
        first = self._min_green_ticks - self._decide_green_left
        if self.phase in ("LVL", "HDT"):
            if not self.signal_locked:
                return max(1, self.planned_green_ticks - self._decide_green_left
                           - self.green_ticks)
            left = self.planned_green_ticks - self.green_ticks
            return max(1, left + int(round(self._yellow / DT)) +
                       int(round(self.all_red / DT)) + first)
        return max(1, self.yellow_ticks_left + self.red_ticks_left + first)

    def _advance_signal_extend(self):
        previous_yellow = self.yellow_phase
        if self.dqn_waiting_action:
            # Stepped past a decision without an answer: commit the switch,
            # the default that keeps a shown countdown truthful.
            self.dqn_waiting_action = False
            self.signal_locked = True
            self.unanswered_decisions += 1
        if self.dqn_action >= 0:
            wanted = "LVL" if self.dqn_action == 0 else "HDT"
            if wanted == self.phase:
                self.planned_green_ticks += self._ext_ticks
                self.extensions += 1
            else:
                self.signal_locked = True
            self.dqn_action = -1
        if (self.phase in ("LVL", "HDT") and not self._phase_change_pending and
                self.green_ticks >= self.planned_green_ticks):
            # Green ran its planned length: yellow of this phase starts now.
            seconds = self.green_ticks * DT
            self.last_green_seconds[self.phase] = seconds
            self.green_log.append((self.phase, round(seconds, 3),
                                   (self.planned_green_ticks - self._min_green_ticks)
                                   // self._ext_ticks))
            self.pending_phase = "HDT" if self.phase == "LVL" else "LVL"
            self._phase_change_pending = True
            self._yellow_from = self.phase
            self.yellow_ticks_left = int(round(self._yellow / DT))
            self.red_ticks_left = int(round(self.all_red / DT))
        if self.yellow_ticks_left > 0:
            self.phase = "none"
            self.yellow_phase = self._yellow_from
            if previous_yellow is None:
                self._yellow_epoch += 1
            self.yellow_ticks_left -= 1
        elif self.red_ticks_left > 0:
            self.yellow_phase = None
            self.phase = "none"
            self.red_ticks_left -= 1
        elif self._phase_change_pending:
            self.phase = self.pending_phase
            self.yellow_phase = None
            self._phase_change_pending = False
            self.planned_green_ticks = self._min_green_ticks
            self.signal_locked = False
        self._update_last_yellow()
        if self.phase in ("LVL", "HDT"):
            self.green_ticks += 1
        else:
            self.green_ticks = 0
        if self._extend_decision_due():
            if self.planned_green_ticks + self._ext_ticks <= self._max_green_ticks:
                self.dqn_waiting_action = True
                self.extension_decisions += 1
            else:
                self.signal_locked = True
                self.auto_locks += 1
        self.next_decision_in_cycles = (1 if self.dqn_waiting_action else
                                        self._ticks_to_next_extend_decision())

    def red_countdown(self):
        """Seconds of red left for the waiting axis once the switch is fixed
        (extension control), else None."""
        if self.signal_control != "extend" or not self.train_mode:
            return None
        if self.phase in ("LVL", "HDT"):
            if not self.signal_locked:
                return None
            left = self.planned_green_ticks - self.green_ticks
            return (left + int(round(self._yellow / DT)) +
                    int(round(self.all_red / DT))) * DT
        return (self.yellow_ticks_left + self.red_ticks_left) * DT

    def red_countdown_display(self):
        """Number shown on the waiting axis' red countdown: only once the
        switch is fixed and at most ``countdown_lock`` seconds, else None."""
        left = self.red_countdown()
        if left is None or left > self.countdown_lock + 1e-9 or left <= 0:
            return None
        return int(math.ceil(left - 1e-9))

    # ------------------------------------------------------------------
    # Observation zone counters (``observation_zone`` > 0): what a camera
    # covering that many metres before each stop line can count. Distances
    # are those of the vehicle reference point to the stop line.
    # ------------------------------------------------------------------
    def _init_observation_zone(self, observation_zone):
        zone = float(observation_zone)
        if not math.isfinite(zone) or zone < 0:
            raise ValueError("observation_zone must be a non-negative number")
        self.observation_zone = zone
        self.zone_arrivals = dict.fromkeys(ARMS, 0)
        self.stopline_crossings = dict.fromkeys(ARMS, 0)
        self.zone_stop_time = {}
        self._zone_seen = set()

    def _measure_zone(self):
        zone = self.observation_zone
        seen = self._zone_seen
        stop_time = self.zone_stop_time
        for v in self.vehicles:
            if v.road != v.in_road:
                continue
            distance = v.approach_end - v.position
            if distance > zone:
                continue
            cid = v.creation_id
            if cid not in seen:
                seen.add(cid)
                self.zone_arrivals[v.arm] += 1
            if v.speed * 3.6 < 1.0:
                stop_time[cid] = stop_time.get(cid, 0.0) + DT
        if self.cycle % 1000 == 0 and seen:
            live = {v.creation_id for v in self.vehicles if v.road == v.in_road}
            seen.intersection_update(live)
            for cid in [c for c in stop_time if c not in live]:
                del stop_time[cid]

    def _update_last_yellow(self):
        if self.yellow_phase is not None:
            self._last_yellow = self.yellow_phase
        elif self.phase in ("LVL", "HDT"):
            self._last_yellow = None

    def action_mask(self):
        """Legal actions (LVL, -, HDT, -) at the current decision tick.

        Keeping the running phase is always legal. Leaving it requires
        ``min_green`` seconds of green; during yellow/all-red the pending
        phase is the only legal choice.
        """
        if self.signal_control == "extend" and self.train_mode:
            if self.dqn_waiting_action:
                return (True, False, True, False)
            current = self.phase if self.phase in ("LVL", "HDT") else self.pending_phase
            return (current == "LVL", False, current == "HDT", False)
        if self.phase in ("LVL", "HDT"):
            current = self.phase
            may_switch = self.green_ticks >= self._min_green_ticks
        else:
            current = self.pending_phase
            may_switch = False
        return (current == "LVL" or may_switch, False,
                current == "HDT" or may_switch, False)

    def set_action(self, action):
        if not self.train_mode or not self.dqn_waiting_action or action not in (0, 2):
            raise ValueError("Action requires a Le Van Luong decision tick and phase 0 or 2")
        if not self.action_mask()[action]:
            # An illegal switch is a hold, never an error: the environment
            # masks it, but baselines and old checkpoints may still ask.
            self.masked_actions += 1
            action = 0 if self.action_mask()[0] else 2
        self.dqn_action = action
        self.dqn_waiting_action = False

    def _advance_signal(self):
        if self.train_mode and self.signal_control == "extend":
            self._advance_signal_extend()
            return
        previous_yellow = self.yellow_phase
        if not self.train_mode:
            self.phase, self.yellow_phase = self._signal()
            if self.yellow_phase is not None and previous_yellow is None:
                self._yellow_epoch += 1
            self._update_last_yellow()
            if self.phase in ("LVL", "HDT"):
                self.green_ticks += 1
            else:
                self.green_ticks = 0
            return
        if self.dqn_action >= 0:
            wanted = "LVL" if self.dqn_action == 0 else "HDT"
            if (wanted != self.phase and self.red_ticks_left == 0 and
                    self.yellow_ticks_left == 0):
                self.pending_phase = wanted
                self._phase_change_pending = True
                self._yellow_from = self.phase if self.phase in ("LVL", "HDT") else None
                self.yellow_ticks_left = (int(round(self._yellow / DT))
                                          if self._yellow_from else 0)
                self.red_ticks_left = int(round(self.all_red / DT))
            self.dqn_action = -1
        if self.yellow_ticks_left > 0:
            # Yellow of the phase being left, then the all-red clearance.
            self.phase = "none"
            self.yellow_phase = self._yellow_from
            if previous_yellow is None:
                self._yellow_epoch += 1
            self.yellow_ticks_left -= 1
        elif self.red_ticks_left > 0:
            self.yellow_phase = None
            self.phase = "none"
            self.red_ticks_left -= 1
        elif self._phase_change_pending:
            self.phase = self.pending_phase
            self.yellow_phase = None
            self._phase_change_pending = False
        self._update_last_yellow()
        if self.phase in ("LVL", "HDT"):
            self.green_ticks += 1
        else:
            self.green_ticks = 0
        if self.cycle > 0 and self.cycle % 50 == 0:
            self.dqn_waiting_action = True
        self.next_decision_in_cycles = (1 if self.dqn_waiting_action else
                                        50 - self.cycle % 50)

    def _spawn(self):
        if self._replay:
            while self._cursor < len(self._rows) and self._rows[self._cursor][0] <= self.cycle:
                _, origin, kind, speed, turn, lane = self._rows[self._cursor]
                self._create_vehicle(ARMS[origin], ("left", "right", "through", "uturn")[turn],
                                     VEHICLE_KINDS[kind], lane, speed, self._cursor)
                self._cursor += 1
            return
        for arm in ARMS:
            if self.rng.random() >= self.flow_per_approach / 3600 * DT:
                continue
            draw = self.rng.random()
            # U-turns take a band of the same draw: with p_uturn = 0 the
            # stream and every turn are those of the three-movement model.
            turn = "left" if draw < self.p_left else (
                "right" if draw < self.p_left + self.p_right else (
                    "uturn" if draw < self.p_left + self.p_right + self.p_uturn
                    else "through"))
            incoming = self.roads[f"{arm}_in"]
            kind = kind_from_draw(self.rng.random(), self.motorbike_ratio,
                                  self.heavy_ratio)
            occupied = self._occupied[kind]
            lanes = traffic_sublanes(incoming, kind)
            minimum, maximum = ((0, lanes - occupied) if turn == "through"
                                else turn_lane_bounds(lanes, occupied, turn))
            lane = self.rng.randrange(minimum, maximum + 1)
            params = self.vehicle_params[kind]
            speed_kmh = max(1.0, self.rng.gauss(params["speed_mean"], params["speed_sd"]))
            self._create_vehicle(arm, turn, kind, lane, speed_kmh)

    def _draw_uturn_option(self, arm, kind, options):
        """Exit lane of a new U-turner (06/12/2026): a car draws uniformly
        from the central lane pool built in ``_uturn_options``, leaving the
        two innermost and two outermost sublanes to motorbikes; a motorbike
        keeps the geometric draw P(e) ~ q**rank (30/11/2026). One draw from
        the dedicated stream per U-turner (even with a single option, so the
        stream does not depend on the geometry of other arms), both in random
        and replay demand."""
        draw = self._uturn_exit_rng.random()
        if kind == "car":
            # The pool has 1 to 3 options; every option is equally likely.
            chosen = options[min(int(draw * len(options)), len(options) - 1)]
        else:
            weights = uturn_exit_weights([o["e"] for o in options], self.uturn_exit_q[kind])
            draw *= sum(weights)
            chosen = options[-1]
            for option, weight in zip(options, weights):
                if draw < weight:
                    chosen = option
                    break
                draw -= weight
        key = f"{arm}:{kind}:e{chosen['e']}"
        self.uturn_exit_counts[key] = self.uturn_exit_counts.get(key, 0) + 1
        return chosen

    def _uturn_option(self, vehicle: Vehicle):
        """The exit option of a U-turning vehicle: the one on its connector
        (several options can share a k, a swing connector among them)."""
        key = (vehicle.arm, vehicle.occupied)
        # (a worker pickled before the ladders keeps the options of the draw)
        for option in self._uturn_lookup.get(key) or self._uturn_options.get(key, ()):
            if option["road"] == vehicle.conn_road:
                return option
        return None

    def _retarget_uturn(self, vehicle: Vehicle):
        """Set an uncommitted U-turner to the next option nearer the median
        with the same start sublane (04/12/2026, MO_HINH_QUAY_DAU.md 4.5), or
        return None when it has none or already entered its connector.

        The start (approach) lane never changes; the fields of the route do:
        the connector, its k and exit sublane, and the ends of the connector
        and of the route (positions on the approach are unaffected)."""
        if (vehicle.maneuver != "uturn" or vehicle.road != vehicle.in_road or
                vehicle.position > vehicle.approach_end):
            return None
        current = self._uturn_option(vehicle)
        if current is None:
            return None
        rungs = self._uturn_ladders[vehicle.arm, vehicle.occupied][current["j"]]
        index = next(i for i, option in enumerate(rungs) if option is current)
        if index + 1 >= len(rungs):
            return None
        option = rungs[index + 1]
        vehicle.uturn_k = option["k"]
        vehicle.uturn_exit = option["e"]
        vehicle.conn_road = option["road"]
        vehicle.connector_end = vehicle.approach_end + self.roads[option["road"]]["length"]
        vehicle.route_end = vehicle.connector_end + self.roads[vehicle.out_road]["length"]
        return option

    def _least_queue_lane(self, arm, kind, occupied, turn, lane):
        """The sublane of the vehicle's corridor whose entry is farthest from
        the last body in its band (21/12/2026): riders and drivers arriving
        at the boundary have already spread over the free width upstream.
        Ties keep the requested sublane, then the nearer one."""
        road = f"{arm}_in"
        lo, hi = self._corridor(road, kind, occupied, turn)
        if hi <= lo:
            return lane
        half = self.vehicle_params[kind]["width"] / 2.0
        length = self.vehicle_params[kind]["length"]
        others = [o for o in self.vehicles if o.road == road and o.position < 40.0]
        best, best_pos = lane, -math.inf
        for cand in (self._lane_positions(road, occupied, lo, hi) if turn == "through" else
                     range(lo, hi + 1)):
            shift = (cand + (occupied - 1) / 2.0) * SUBLANE_WIDTH
            pos = 40.0
            for other in others:
                if abs(shift - other.current_lateral_shift) >= half + self._half_width(other) + LATERAL_CLEARANCE:
                    continue
                pos = min(pos, other.position - (length + other.length) / 2 -
                          max(self.standstill_clearance, other.gap))
            pos = min(pos, 40.0) - 0.01 * abs(cand - lane)
            if pos > best_pos + 1e-9:
                best, best_pos = cand, pos
        return best

    def _clear_entry_position(self, road, position, shift, length, half_width):
        """Move an entry position back until the new body touches no body.

        The placement above compares sideways bands; a body yawed or
        swept out of its band (a two-axle body mid-merge) could still
        reach over the entry. A body placed into another stays in contact:
        the final guard puts the other back every tick and it never moves
        again (seed 1, x1.3, 01/12/2026: a through truck at the SW entry,
        the approach locked for the rest of the run).
        """
        geometry = self._geometry_roads[road]
        reach = length + self._max_vehicle_length + 2.0
        others = [other for other in self.vehicles
                  if other.road == road and other.position - position <= reach]
        if not others:
            return position
        memo = {}
        bodies = [self._body_entry(other, memo)[0] for other in others]
        for _ in range(80):
            mine = body_polygon(geometry.pose(position, shift), length=length,
                                width=2.0 * half_width)
            if not any(polygons_overlap(mine, poly, LATERAL_CLEARANCE / 2.0)
                       for polys in bodies for poly in polys):
                return position
            position -= 0.5
        return position

    def _create_vehicle(self, arm, turn, kind, lane, speed_kmh, demand_row_id=-1):
        """Add a vehicle. ``kind`` is a type name ("motorbike", "car",
        "heavy"), a demand code (0, 1, 2) or the legacy car flag (bool)."""
        kind = vehicle_kind(kind)
        is_car = kind != "motorbike"
        if (kind == "heavy" and turn == "right" and self.mode == "safe" and
                self._heavy_right_lane.get(f"{arm}_{self._right_target(arm)}") is None):
            # No sublane of this right turn is wide enough for the heavy
            # vehicle's minimum turning radius: it goes straight on instead.
            turn = "through"
            self.heavy_turns_rerouted += 1
        option = None
        if turn == "uturn":
            options = self._uturn_options.get((arm, self._occupied[kind]))
            if options is None:
                # Heavy vehicles do not U-turn, nor does a type whose minimum
                # turning radius no U-turn sublane allows: it turns left
                # instead (same corridor and signal phase).
                turn = "left"
                self.uturns_rerouted += 1
            else:
                option = self._draw_uturn_option(arm, kind, options)
        connector = (self.roads[option["road"]]
                     if option is not None else self._connectors_by_turn[arm, turn])
        target = connector["to_arm"]
        incoming = self.roads[f"{arm}_in"]
        outgoing = self.roads[f"{target}_out"]
        kind_params = self.vehicle_params[kind]
        occupied = self._occupied[kind]
        if not math.isfinite(speed_kmh) or speed_kmh <= 0:
            raise ValueError("Invalid lane or requested speed")
        lane = self._regular_spawn_lane(incoming, occupied, lane, kind)
        # Through traffic can enter from any sublane; it must merge before
        # joining the signal queue. Turning requests keep their turn corridor;
        # a U-turn starts in the one sublane its type turns from.
        if turn == "uturn":
            lane = option["lane"]
        elif turn != "through" or self.mode == "safe":
            # (20/12/2026, safe mode) Through traffic also arrives inside its
            # own corridor. Spawned at the kerb or the median, through cars
            # had to merge into a corridor one car wide inside a standing
            # queue; they stood in the turn corridors and held the right and
            # left turners behind them for whole cycles.
            lanes_kind = traffic_sublanes(incoming, kind)
            lane_min, lane_max = self._corridor(f"{arm}_in", kind, occupied, turn)
            if turn == "through" and lane_max >= lane_min:
                # Spread the request over the corridor (a request drawn
                # over the whole width keeps its relative position).
                spawn_lanes = max(1, lanes_kind - occupied + 1)
                lane = lane_min + min(lane, spawn_lanes - 1) * (lane_max - lane_min + 1) // spawn_lanes
            lane = min(max(lane, lane_min), lane_max)
        if self.spawn_least_queue and self.mode == "safe" and turn != "uturn":
            lane = self._least_queue_lane(arm, kind, occupied, turn, lane)
        elif self.cars_in_lanes and turn == "through" and occupied > 1:
            lane = min(self._lane_positions(f"{arm}_in", occupied, *self._corridor(
                f"{arm}_in", kind, occupied, turn)), key=lambda k: abs(k - lane))
        approach_end = incoming["length"]
        connector_end = approach_end + connector["length"]
        initial_shift = (lane + (occupied - 1) / 2.0) * SUBLANE_WIDTH
        length = kind_params["length"]
        position = 0.0
        new_half_width = kind_params["width"] / 2.0
        for other in self.vehicles if self.mode == "safe" else ():
            if other.road != f"{arm}_in":
                continue
            if abs(initial_shift - other.current_lateral_shift) >= (
                    new_half_width + self._half_width(other) + LATERAL_CLEARANCE):
                continue
            position = min(position, other.position - (length + other.length) / 2
                           - max(self.standstill_clearance, other.gap))
        if self.mode == "safe":
            position = self._clear_entry_position(
                f"{arm}_in", position, initial_shift, length, new_half_width)
        # Vehicles arrive from upstream at speed, not from rest at the model
        # boundary. Enter at the desired speed, lowered to what the headway
        # to the vehicle ahead in the same lateral band allows (IDM steady
        # state and the ability to stop behind it at comfortable braking).
        entry_speed = 0.0
        if self.mode == "safe":
            entry_speed = min(speed_kmh / 3.6, 60.0 / 3.6)
            for other in self.vehicles:
                if other.road != f"{arm}_in" or other.position < position:
                    continue
                if abs(initial_shift - other.current_lateral_shift) >= (
                        new_half_width + self._half_width(other) + LATERAL_CLEARANCE):
                    continue
                room = (other.position - position - (length + other.length) / 2
                        - kind_params["gap"])
                if room <= 0.0:
                    entry_speed = 0.0
                    break
                entry_speed = min(
                    entry_speed, room / kind_params["headway"],
                    math.sqrt(other.speed * other.speed +
                              2.0 * kind_params["decel"] * room))
        creation_id = self._next_creation_id
        self._next_creation_id += 1
        # Fixed for each vehicle and seed; do not consume the demand RNG.
        queue_rng = random.Random((self.seed * 1000003) ^ (creation_id * 9176) ^ ARMS.index(arm))
        queue_stop_offset = (queue_rng.uniform(0.0, 1.8 if not is_car else 1.2)
                             if self.mode == "safe" else 0.0)
        route_min, route_max = self._corridor(f"{arm}_in", kind, occupied, turn)
        initial_merge_ready = (self.mode == "safe" and turn == "through" and
                               not route_min <= lane <= route_max)
        self._max_vehicle_length = max(self._max_vehicle_length, length)
        self._max_vehicle_gap = max(self._max_vehicle_gap, kind_params["gap"])
        self.vehicles.append(Vehicle(
            arm=arm, to_arm=target, maneuver=turn, lane=lane, occupied=occupied,
            uturn_exit=option["e"] if option is not None else -1,
            uturn_k=option["k"] if option is not None else -1,
            uturn_want=option["e"] if option is not None else -1,
            length=length, desired=speed_kmh / 3.6,
            accel=kind_params["accel"], decel=kind_params["decel"],
            gap=kind_params["gap"], headway=kind_params["headway"],
            approach_end=approach_end,
            connector_end=connector_end,
            route_end=connector_end + outgoing["length"],
            road=("" if self.mode == "gama_2025_6_4" else f"{arm}_in"),
            creation_id=creation_id,
            created_cycle=self.cycle,
            position=position,
            speed=entry_speed,
            demand_row_id=demand_row_id,
            current_lateral_shift=initial_shift,
            start_lateral_shift=initial_shift,
            target_lateral_shift=initial_shift,
            lane_change_progress=1.0,
            lateral_duration=LATERAL_DURATION[kind],
            queue_stop_offset=queue_stop_offset,
            kind=kind, half_width=new_half_width,
            wheelbase=(kind_params["length"] - kind_params["front_overhang"] -
                       kind_params["rear_overhang"]) if "front_overhang" in kind_params else 0.0,
            front_overhang=kind_params.get("front_overhang", 0.0),
            lat_accel=kind_params.get("lat_accel", 0.0),
            time_since_lane_change=0.8 if initial_merge_ready else 0.0,
            gama_entered=self.mode != "gama_2025_6_4"))
        self.created += 1

    @cython.annotation_typing(True)
    def _destination_has_room(self, vehicle: Vehicle):
        """Require the complete vehicle plus a buffer to fit beyond the connector."""
        other: Vehicle
        target = vehicle.to_arm
        target_road = f"{target}_out"
        out_length = self.roads[target_road]["length"]
        target_shift = (self._mapped_lane(vehicle, vehicle.lane,
                                          vehicle.in_road,
                                          vehicle.conn_road) +
                        (vehicle.occupied - 1) / 2.0) * SUBLANE_WIDTH
        groups = getattr(self, "_dest_groups", None)
        pool = (groups.get(target, ()) if groups is not None else self.vehicles)
        for other in pool:
            if other is vehicle or other.to_arm != target:
                continue
            other_road, _ = self._road_state(other)
            # Express the other vehicle's center relative to this movement's
            # connector/exit boundary. Vehicles still on a connector may
            # already occupy the first metres of the common exit.
            if other_road == target_road:
                other_progress = other.position - other.connector_end
            elif other_road == other.conn_road:
                other_progress = other.position - other.connector_end
            else:
                continue
            other_shift = other.current_lateral_shift
            if abs(target_shift - other_shift) >= (
                    self._half_width(vehicle) + self._half_width(other) + LATERAL_CLEARANCE):
                continue
            # A vehicle still approaching the exit does not occupy downstream
            # space until its front reaches the connector/exit seam.
            if other_progress + other.length / 2 <= 0.0:
                continue
            if (other_progress - other.length / 2 <
                    vehicle.length / 2 + max(1.5, vehicle.gap) + max(0.0, vehicle.speed * 0.4)):
                return False
        # Also reject routes too short to contain the whole body at the entry.
        return out_length >= vehicle.length + max(1.0, vehicle.gap)

    def _lane_movement_id(self, vehicle, on_connector=False):
        base = vehicle.conn_road
        lane = (vehicle.lane if on_connector else self._mapped_lane(
            vehicle, vehicle.lane, vehicle.in_road, base))
        return f"{base}@{lane}:{vehicle.occupied}"

    @cython.annotation_typing(True)
    def _leader_advance(self, leader: Vehicle | None, road, moved_ids):
        """Distance the leader is still expected to cover this tick.

        A leader processed earlier in this sequential pass has already moved
        and its lane-map entry holds the new position, so adding its advance
        again would let the follower encroach and be pushed back afterwards.
        A leader without permission to cross the stop line will not pass its
        stop point: counting a full step of it let the follower close in on
        a leader that then stopped short, and the road guard pushed the
        follower back (a few cm, 16/11/2026).
        """
        if (leader is None or id(leader) in moved_ids or leader.road != road or
                leader.speed <= 0.5):
            return 0.0
        advance = max(0.0, leader.speed * DT - 0.5 * leader.decel * DT * DT)
        if leader.leading_heavy or (self.mode == "safe" and road.endswith(("_in", "_out"))):
            # The leader follows a truck or bus, which can stop short (it is
            # held by a junction stop, or yaws through a lane change): count
            # no more than the leader's own room. The same holds in a creeping
            # queue: a leader that is itself right behind its own leader
            # moves only what that gap allows (seed 2: a motorbike counted on
            # its leader's full step, the leader stopped 1 m behind a car,
            # and the road guard pushed the follower back 1.8 cm).
            room = leader.leading_distance
            road, position = leader.leading_from
            if road == leader.road:
                # The gap was measured before the leader's own last move.
                room -= leader.position - position
            advance = min(advance, max(0.0, room - max(self.standstill_clearance, leader.gap)))
        if (self.mode == "safe" and road == leader.in_road and
                not leader.junction_entry_token and
                leader.creation_id not in self._junction_grants):
            stop = self._stop_position(leader)
            room = stop - leader.position
            if -1e-8 <= room <= leader.speed * DT + leader.speed ** 2 / (2.0 * leader.decel):
                # It is about to hold at its stop point and may brake up to
                # ``max_decel`` to do so (a signal change revokes grants).
                hard_stop = (leader.speed ** 2 / (2.0 * self.max_decel)
                             if leader.speed <= self.max_decel * DT else
                             leader.speed * DT - 0.5 * self.max_decel * DT * DT)
                advance = min(advance, max(0.0, room), hard_stop)
        return advance

    def _new_road_lanes(self, road):
        # Shared occupancy must index all physical cells, including bikes
        # in BRT, even though candidate lanes are class-specific.
        n = self.roads[road].get("physical_num_lanes", self.roads[road]["num_lanes"])
        if self.mode == "gama_2025_6_4":
            # GAMA parity mode never uses the safe-mode neighbour scans.
            return [[] for _ in range(n)]
        index = self._road_index.setdefault(road, _RoadIndex())
        return [_Sublane(index) for _ in range(n)]

    def _sweep_bodies_ahead(self, vehicle, road, progress):
        """Bodies ahead on ``road`` that a vehicle moving sideways overlaps.

        Half-way through a sideways move the body spans two bands, and the
        lane-map leader is the one of the target band only. Returns
        ``(bumper gap, body)`` for every body ahead (within the road guard's
        window) that the band from the current to the target offset
        overlaps, as ``_resolve_road_conflicts`` measures it. Bodies alongside
        (overlapping lengthwise) are left to the lateral checks of the move.
        """
        lo_shift = min(vehicle.current_lateral_shift, vehicle.target_lateral_shift)
        hi_shift = max(vehicle.current_lateral_shift, vehicle.target_lateral_shift)
        found = []
        for other in self._nearby(road, progress, progress + 6.0 + self._length_slack()):
            if other is vehicle:
                continue
            other_road, other_progress = self._road_state(other)
            if other_road != road or other_progress <= progress:
                continue
            bumper = other_progress - progress - (vehicle.length + other.length) / 2.0
            if bumper < 0.0:
                continue  # alongside: the sideways move itself keeps clear
            if max(lo_shift - other.current_lateral_shift,
                   other.current_lateral_shift - hi_shift, 0.0) >= (
                       vehicle.half_width + other.half_width + LATERAL_CLEARANCE):
                continue
            found.append((bumper, other))
        return found

    def _nearby(self, road, low, high):
        """Superset of vehicles that may lie on ``road`` within [low, high]."""
        index = self._road_index.get(road)
        found = (index.window(low - INDEX_MARGIN, high + INDEX_MARGIN)
                 if index is not None else [])
        return found + self._exited_this_tick if self._exited_this_tick else found

    def _closes_on_neighbour(self, vehicle, next_shift):
        """Whether a sideways step near or past the stop line closes on a body of the same
        approach that is on another road (on the other side of the line, or on another
        connector), beside it or within reach ahead or behind.

        Sideways offsets are road-local, so the checks along one road miss it. A rider
        that moved sideways just past the line closed on the next one, still before it,
        and a car that drifted back to the middle of its sublanes hit the left turner
        beside it; the body guard then stopped one of them dead from 6 m/s (22/12/2026)."""
        s = vehicle.position - vehicle.approach_end
        if vehicle.road == vehicle.conn_road:
            if s > 30.0:
                return False
            geometry, progress = self._geometry_roads[vehicle.conn_road], s
        elif vehicle.road == vehicle.in_road and s > -6.0:
            geometry, progress = self._geometry_roads[vehicle.in_road], vehicle.position
        else:
            return False
        here = geometry.pose(progress, vehicle.current_lateral_shift)
        there = geometry.pose(progress, next_shift)
        nx, ny = there.x - here.x, there.y - here.y
        step = math.hypot(nx, ny)
        if step < 1e-6:
            return False
        nx, ny, tx, ty = nx / step, ny / step, here.tx, here.ty
        half = vehicle.length / 2.0
        for other in self.vehicles:
            if other.arm != vehicle.arm or other.road == vehicle.road:
                continue
            if vehicle.speed < 1.0 and other.speed < 1.0:
                continue                      # in a queue the body guard is enough
            if other.road == other.in_road:
                if other.approach_end - other.position > 12.0:
                    continue
                q_progress = other.position
            elif other.road == other.conn_road:
                q_progress = other.position - other.approach_end
            else:
                continue
            q = (self._rigid_pose(other) if other.wheelbase > 0.0 else
                 self._geometry_roads[other.road].pose(q_progress, other.current_lateral_shift))
            rx, ry = q.x - here.x, q.y - here.y
            side = rx * nx + ry * ny
            if side <= 0.0 or side > 4.0:
                continue                      # it moves away from that body
            cos, sin = abs(q.tx * tx + q.ty * ty), abs(q.tx * ty - q.ty * tx)
            o_half, o_width = other.length / 2.0, other.half_width
            if (side - step - vehicle.half_width - (o_half * sin + o_width * cos) >=
                    LATERAL_CLEARANCE):
                continue
            along = rx * tx + ry * ty
            closing = (vehicle.speed - other.speed * cos if along > 0.0
                       else other.speed * cos - vehicle.speed)
            if abs(along) - half - (o_half * cos + o_width * sin) < 0.5 + max(0.0, closing):
                return True
        return False

    @staticmethod
    def _moving_away(current, target, other_lo, other_hi):
        """True when a lateral move from ``current`` to ``target`` heads away
        from a body occupying ``[other_lo, other_hi]`` (never closer to it).

        Lateral clearance checks must only block moves that reduce the gap;
        otherwise two bodies that are already close block each other's
        escape and freeze half-way lane changes indefinitely.
        """
        if target > current:
            return other_hi <= current
        if target < current:
            return other_lo >= current
        return False

    @cython.annotation_typing(True)
    def _can_enter_lane(self, vehicle: Vehicle):
        """Whether the vehicle's current sublane lets it cross the stop line.

        Single source for the lane condition used by ``can_cross`` in
        ``_move`` and for issuing junction requests/entry tokens.
        """
        return (self.mode == "gama_2025_6_4" or
                self._route_target_lane(vehicle) == vehicle.lane)

    @staticmethod
    def _arm_in_phase(arm, phase):
        return ((arm in ("NE", "SW") and phase == "LVL") or
                (arm in ("SE", "NW") and phase == "HDT"))

    def _arm_is_yellow(self, arm):
        if getattr(self, "signal_plan", "two_phase") == "split_hdt" and not self.train_mode:
            if arm in ("NE", "SW"):
                return self._head_state("LVL") == "yellow"
            if arm == "SE":
                return self._head_state("SE") == "yellow"
            return self._head_state("NW_T") == "yellow" or self._head_state("NW_L") == "yellow"
        return ((arm in ("NE", "SW") and self.yellow_phase == "LVL") or
                (arm in ("SE", "NW") and self.yellow_phase == "HDT"))

    @cython.annotation_typing(True)
    def _green_for(self, vehicle: Vehicle):
        """Whether this vehicle may proceed through its stop line now.

        Green for its movement, or yellow with a "go" decision. In GAMA mode (no
        yellow) this is exactly ``_arm_is_green``.
        """
        # The site's right-turn movement is permissive on red. It still needs
        # a junction grant and downstream room; signal permission alone never
        # authorizes entry into a conflicting through stream.
        if self.mode == "safe" and vehicle.maneuver == "right":
            return True
        if self._movement_is_green(vehicle.arm, vehicle.maneuver):
            return not self._countdown_stops(vehicle)
        y_epoch = self._movement_yellow_epoch(vehicle.arm, vehicle.maneuver)
        if not self._movement_is_yellow(vehicle.arm, vehicle.maneuver):
            # A "go" decision taken during the last yellow stays valid through
            # the following all-red (the vehicle runs the early red, as
            # observed by Chauhan et al.); it lapses at the next green onset.
            return (self._movement_in_post_yellow_all_red(vehicle.arm, vehicle.maneuver) and
                    vehicle.yellow_epoch == y_epoch and vehicle.yellow_go)
        if vehicle.yellow_epoch != y_epoch:
            vehicle.yellow_go = self._decide_stop_or_go(vehicle)
            vehicle.yellow_epoch = y_epoch
        return vehicle.yellow_go

    def stop_or_go_probability(self, vehicle):
        """P(pass) of the Chauhan et al. (2022) point-data logit."""
        c = CHAUHAN2022_PDM
        x = max(0.0, vehicle.approach_end - vehicle.position - vehicle.length / 2.0)
        utility = c["constant"] + c["speed"] * max(0.0, vehicle.speed) + c["distance"] * x
        if vehicle.kind != "motorbike":
            utility += c[vehicle.kind]
        width = self._lane_count(vehicle.in_road, vehicle.kind) * SUBLANE_WIDTH
        fraction = vehicle.current_lateral_shift / max(width, 1e-9)
        # Sublanes are counted from the right (kerb) side: thirds of the
        # carriageway map to kerb / intermediate / median-side lanes.
        if fraction >= 2.0 / 3.0:
            utility += c["median_lane"]
        elif fraction >= 1.0 / 3.0:
            utility += c["intermediate_lane"]
        return 1.0 / (1.0 + math.exp(-utility))

    def _stop_decel_limit(self, vehicle):
        return STOP_GO_MAX_DECEL * min(1.0, vehicle.decel / DEFAULT_VEHICLE_PARAMS["car"]["decel"])

    def _green_remaining(self):
        """Seconds of green left on the countdown, None if not known."""
        if (self.train_mode and self.signal_control == "extend" and
                self.phase in ("LVL", "HDT")):
            if not self.signal_locked:
                return None
            return max(0.0, (self.planned_green_ticks - self.green_ticks) * DT)
        if self.train_mode or self.phase not in ("LVL", "HDT"):
            return None
        length = self.green_lvl + self.green_hdt + 2 * self.all_red
        if length <= 0:
            return None
        t = (max(0, self.cycle - 1) * DT) % length
        if self.phase == "LVL":
            end = self.green_lvl - self._yellow
        else:
            end = self.green_lvl + self.all_red + self.green_hdt - self._yellow
        return max(0.0, end - t)

    def _green_remaining_for(self, arm, maneuver):
        if getattr(self, "signal_plan", "two_phase") != "split_hdt" or self.train_mode:
            return self._green_remaining()
        head = self._signal_head_id(arm, maneuver)
        _, t, g0, g1, _, _, _, _, _ = self._head_cycle_time(head)
        if g0 - 1e-9 <= t < g1 - 1e-9:
            return max(0.0, g1 - t)
        return None

    def countdown_cross_probability(self, vehicle, seconds_left):
        """P(cross) of the Chiou & Chang (2010) logit with a countdown."""
        c = CHIOU2010_GSCD
        d = max(0.0, self._stop_position(vehicle) - vehicle.position)
        u = (c["constant"] + c["T"] * seconds_left + c["D"] * d +
             c["V"] * max(0.0, vehicle.speed) * 3.6)
        return 1.0 / (1.0 + math.exp(-max(-60.0, min(60.0, u))))

    def _countdown_stops(self, vehicle):
        """Whether this vehicle has chosen to stop at the end of this green."""
        c_epoch = self._movement_countdown_epoch(vehicle.arm, vehicle.maneuver)
        if vehicle.countdown_stop_epoch == c_epoch:
            return True
        if (not self.countdown or self._yellow <= 0.0 or self.mode != "safe" or
                vehicle.road != vehicle.in_road):
            return False
        left = self._green_remaining_for(vehicle.arm, vehicle.maneuver)
        if left is None or left > COUNTDOWN_WINDOW or left <= 0.0:
            return False
        stop = self._stop_position(vehicle)
        room = stop - vehicle.position
        if room <= 1e-8:
            return False  # on or past the line
        shown = math.ceil(left - 1e-9)
        draw = random.Random((self.seed * 6151) ^ (vehicle.creation_id * 92821)
                             ^ (c_epoch * 15485863)).random()
        if draw < self.countdown_cross_probability(vehicle, shown):
            return False
        if vehicle.speed * vehicle.speed / (2.0 * max(room, 0.05)) > self._stop_decel_limit(vehicle):
            return False  # too late to stop: it keeps going
        vehicle.countdown_stop_epoch = c_epoch
        self.countdown_stops += 1
        return True

    def _lapse_yellow_go(self):
        """A yellow "go" lapses at the opposing green (``yellow_go_lapse``).

        Called every tick of a green. A vehicle of a movement that is not green
        that still holds a "go" of the last yellow has it examined once, at
        the first tick of the opposing green. Left alone: a vehicle whose
        nose is over the line, one that cannot stop before the line, a right
        turner (permissive on red) and one still before its stop point (the
        stale-token rule voids its token). A vehicle past its stop point whose
        nose is before the line and that can stop loses its token and its stop
        point moves to where it stops: the vehicle stays before the line.
        """
        split = getattr(self, "signal_plan", "two_phase") == "split_hdt" and not self.train_mode
        for vehicle in self.vehicles:
            if not vehicle.yellow_go:
                continue
            if split:
                if (vehicle.maneuver == "right" or
                        self._movement_is_green(vehicle.arm, vehicle.maneuver) or
                        self._movement_is_yellow(vehicle.arm, vehicle.maneuver) or
                        self._movement_in_post_yellow_all_red(vehicle.arm, vehicle.maneuver)):
                    continue
            elif self._arm_is_green(vehicle.arm):
                continue
            vehicle.yellow_go = False
            if vehicle.road != vehicle.in_road or vehicle.maneuver == "right":
                continue
            stop = self._stop_position(vehicle)
            if vehicle.position <= stop + 1e-8:
                continue
            room = vehicle.approach_end - vehicle.position - vehicle.length / 2.0
            if room <= 0.0:
                continue
            speed = max(0.0, vehicle.speed)
            if speed * speed / (2.0 * max(room, 0.05)) > self._stop_decel_limit(vehicle):
                continue
            distance = min(speed * speed / (2.0 * max(1.0, vehicle.decel)), room)
            vehicle.queue_stop_offset = (vehicle.approach_end - vehicle.length / 2.0 - STOP_MARGIN
                                         - (vehicle.position + distance))
            vehicle.junction_entry_token = False
            vehicle.junction_wait_since = None
            vehicle.token_stall_time = 0.0
            self.yellow_go_lapsed += 1

    def _decide_stop_or_go(self, vehicle):
        if vehicle.road != vehicle.in_road:
            return True
        stop = self._stop_position(vehicle)
        if (self.yellow_standing_stop and vehicle.speed < YELLOW_STANDING_SPEED and
                vehicle.position + vehicle.length / 2.0 < vehicle.approach_end):
            # Standing before its line: it stays (YELLOW_STANDING_SPEED).
            if vehicle.position > stop + 1e-8:
                # It rolled on into the margin between its stop point and the
                # line: its stop point is where it stands. Past the stop point
                # it would count as committed, keep its entry token and run
                # the red as soon as the negotiator releases it.
                vehicle.queue_stop_offset -= vehicle.position - stop
            return False
        if vehicle.position > stop + 1e-8:
            return True
        y_epoch = self._movement_yellow_epoch(vehicle.arm, vehicle.maneuver)
        if self.yellow_rule == "law":
            # Must stop unless it cannot (see YELLOW_BRAKE_RESPONSE).
            if vehicle.countdown_stop_epoch == y_epoch - 1:
                return False
            room = stop - vehicle.position
            v = max(0.0, vehicle.speed)
            need = v * YELLOW_BRAKE_RESPONSE + v * v / (2.0 * self._stop_decel_limit(vehicle))
            if need > room:
                self.yellow_forced_go += 1
                return True
            return False
        x = vehicle.approach_end - vehicle.position - vehicle.length / 2.0
        if x > STOP_GO_MAX_DISTANCE:
            return False
        # A permissive yellow decision is only meaningful if the vehicle can
        # reach the junction before the opposing green. Otherwise a distant
        # vehicle can keep full speed throughout yellow and all-red, then be
        # stopped in one tick when its grant expires.
        clearance_time = self._yellow + self.all_red
        speed_limit = min(vehicle.desired, 60.0 / 3.6)
        cap_now = self._curve_speed_cap(vehicle)
        if math.isfinite(cap_now):
            # A turning vehicle slows for its curve: its mean speed over the
            # remaining approach lies between the cap here and at the line.
            cap_line = math.sqrt(max(0.0, cap_now * cap_now -
                                     2.0 * self.curve_decel * max(0.0, x)))
            speed_limit = min(speed_limit, 0.5 * (cap_now + cap_line))
        cruise_speed = max(0.0, min(vehicle.speed, speed_limit))
        accel_time = min(clearance_time,
                         max(0.0, speed_limit - cruise_speed) /
                         max(0.1, vehicle.accel))
        reachable = (cruise_speed * accel_time +
                     0.5 * vehicle.accel * accel_time * accel_time +
                     speed_limit * (clearance_time - accel_time))
        if x > reachable - 1.0:
            return False
        room = max(0.05, stop - vehicle.position)
        if vehicle.speed * vehicle.speed / (2.0 * room) > STOP_GO_MAX_DECEL:
            return True
        # Deterministic per vehicle and yellow interval; never consumes the
        # demand RNG.
        draw = random.Random((self.seed * 7919) ^ (vehicle.creation_id * 104729)
                             ^ (y_epoch * 1299709)).random()
        return draw < self.stop_or_go_probability(vehicle)

    def _arm_is_green(self, arm):
        if getattr(self, "signal_plan", "two_phase") == "split_hdt" and not self.train_mode:
            if arm in ("NE", "SW"):
                return self._head_state("LVL") == "green"
            if arm == "SE":
                return self._head_state("SE") == "green"
            return self._head_state("NW_T") == "green" or self._head_state("NW_L") == "green"
        return ((arm in ("NE", "SW") and self.phase == "LVL") or
                (arm in ("SE", "NW") and self.phase == "HDT"))

    def _reserve_junction(self):
        """Atomically arbitrate all green approach requests and refresh occupants."""
        now = self.cycle * DT
        live = {str(v.creation_id): v for v in self.vehicles}
        # Vehicles grouped by destination arm for ``_destination_has_room``;
        # nothing moves inside this method, so the grouping stays exact.
        self._dest_groups = {}
        for item in self.vehicles:
            self._dest_groups.setdefault(item.to_arm, []).append(item)
        # An entry token is a grant to cross the stop line while the arm is
        # green. If the signal leaves green before the front crosses the line
        # (all-red/clearance or a hold at the end of green) the grant is void.
        # Keeping it would leave a motionless "committed" phantom on the stop
        # line that blocks every conflicting movement of the next phase.
        # The grant is also void while the vehicle is outside its route
        # corridor (it cannot legally cross, see ``_can_enter_lane``) or has
        # stood still for TOKEN_STALL_LIMIT s: a motionless committed request
        # would otherwise block every conflicting movement indefinitely.
        for vehicle in self.vehicles:
            if not (vehicle.junction_entry_token and vehicle.road == vehicle.in_road
                    and vehicle.position <= self._stop_position(vehicle) + 1e-8):
                vehicle.token_stall_time = 0.0
                continue
            vehicle.token_stall_time = (vehicle.token_stall_time + DT
                                        if vehicle.speed < 0.1 else 0.0)
            stalled = vehicle.token_stall_time >= TOKEN_STALL_LIMIT - 1e-9
            if (not self._green_for(vehicle) or
                    not self._can_enter_lane(vehicle) or stalled):
                if stalled:
                    # Step aside for one second so conflicting traffic can
                    # use the window this vehicle failed to use.
                    vehicle.token_cooldown_until = now + TOKEN_STALL_COOLDOWN
                vehicle.junction_entry_token = False
                vehicle.junction_wait_since = None
                vehicle.token_stall_time = 0.0
        for vehicle_id, reservation in tuple(self._conflict_engine.reservations.items()):
            vehicle = live.get(vehicle_id)
            if (vehicle is None or
                    vehicle.position - vehicle.connector_end >= vehicle.length / 2):
                self._conflict_engine.release(vehicle_id)
        prev_grants = set(self._junction_grants)
        requests = []
        for vehicle in self.vehicles:
            road, _ = self._road_state(vehicle)
            base_movement_id = vehicle.conn_road
            if road == base_movement_id:
                movement_id = self._lane_movement_id(vehicle, on_connector=True)
                connector_s = max(0.0, vehicle.position - vehicle.approach_end)
                requests.append(MovementRequest(
                    vehicle_id=str(vehicle.creation_id), movement_id=movement_id,
                    speed=max(0.1, vehicle.speed), vehicle_length=vehicle.length,
                    turn=vehicle.maneuver, committed=True,
                    connector_s=connector_s, downstream_clear=True,
                    waiting_since=vehicle.junction_wait_since,
                    accel=vehicle.accel, desired_speed=vehicle.desired,
                    speed0=max(0.0, vehicle.speed), entry_distance=0.0))
                continue
            if road != vehicle.in_road:
                continue
            movement_id = self._lane_movement_id(vehicle)
            green = self._green_for(vehicle)
            stop_position = self._stop_position(vehicle)
            committed_approach = vehicle.position > stop_position + 1e-8
            physically_entered = (vehicle.position + vehicle.length / 2 >=
                                  vehicle.approach_end)
            if not (committed_approach or vehicle.junction_entry_token) and not green:
                vehicle.junction_wait_since = None
                continue
            if not committed_approach and (not self._can_enter_lane(vehicle) or
                                           now < vehicle.token_cooldown_until):
                # Still merging into its route corridor, or yielding after a
                # stalled grant: no junction request this tick.
                continue
            distance = max(0.0, (vehicle.approach_end if
                                 (committed_approach or vehicle.junction_entry_token)
                                 else stop_position) - vehicle.position)
            req_horizon = (max(28.0, vehicle.speed * vehicle.speed / (2.0 * max(1.0, vehicle.decel))
                               + vehicle.speed * 0.8 + 4.0)
                           if vehicle.speed > 3.0 else max(8.0, vehicle.speed * 2.0 + 2.0))
            if (not committed_approach and not vehicle.junction_entry_token and
                    distance > req_horizon):
                continue
            approach_speed = max(0.0, vehicle.speed)
            # Predict entry ETA using realistic startup acceleration from rest so
            # stopped front-of-line vehicles are not endlessly overtaken by faster
            # distant vehicles, and do not inflate connector occupancy at 2.0 m/s.
            entry_offset = (0.0 if (committed_approach or vehicle.junction_entry_token) else
                            max(0.0, vehicle.approach_end - stop_position))
            rem = distance + entry_offset
            a_eff = max(0.5, vehicle.accel)
            t_accel = (-approach_speed + math.sqrt(
                approach_speed * approach_speed + 2.0 * a_eff * rem)) / a_eff
            arrival = now + (min(t_accel, rem / approach_speed)
                             if approach_speed > 0.5 else t_accel)
            braking_dist = approach_speed * approach_speed / (2.0 * max(1.0, vehicle.decel))
            dilemma_hold = (not committed_approach and not vehicle.junction_entry_token and
                            vehicle.creation_id in prev_grants and approach_speed >= 4.0 and
                            distance <= braking_dist and
                            vehicle.leading_distance > distance + 2.0)
            requests.append(MovementRequest(
                vehicle_id=str(vehicle.creation_id), movement_id=movement_id,
                approach_distance=distance, speed=max(4.5, approach_speed * 0.9),
                vehicle_length=vehicle.length, turn=vehicle.maneuver,
                committed=((committed_approach or vehicle.junction_entry_token or dilemma_hold)
                           and (vehicle.maneuver != "right" or physically_entered)),
                downstream_clear=(True if (dilemma_hold or
                                           ((committed_approach or vehicle.junction_entry_token)
                                            and vehicle.maneuver != "right")) else
                                  self._destination_has_room(vehicle)),
                arrival_time=arrival, waiting_since=vehicle.junction_wait_since,
                accel=vehicle.accel, desired_speed=vehicle.desired,
                speed0=max(0.0, vehicle.speed), entry_distance=rem))
        lane_map = {r.movement_id: self._lane_movement_defs[r.movement_id]
                    for r in requests if r.movement_id in self._lane_movement_defs}
        lane_conflicts = object.__new__(ConflictMap)
        lane_conflicts.movements = lane_map
        lane_conflicts.clearance = 1.0
        lane_conflicts.default_vehicle_length = LIGHT_VEHICLE_LENGTH
        lane_conflicts.near_miss_distance = 1.85
        lane_conflicts.conflicts = {}
        lane_conflicts.near_miss_pairs = set()
        ids = sorted(lane_map)
        for i, aid in enumerate(ids):
            for bid in ids[i + 1:]:
                key = (aid, bid)
                if key not in self._lane_conflict_pair_cache:
                    base_a, spec_a = aid.split("@", 1)
                    lane_a, occ_a = (int(x) for x in spec_a.split(":"))
                    base_b, spec_b = bid.split("@", 1)
                    lane_b, occ_b = (int(x) for x in spec_b.split(":"))
                    if base_a == base_b:
                        if lane_a < lane_b + occ_b and lane_b < lane_a + occ_a:
                            m = lane_map[aid]
                            self._lane_conflict_pair_cache[key] = ConflictMap._pair(
                                lane_conflicts, m, lane_map[bid])[0]
                        else:
                            self._lane_conflict_pair_cache[key] = ()
                    else:
                        half_a = self._half_width_by_occupied[occ_a]
                        half_b = self._half_width_by_occupied[occ_b]
                        lane_conflicts.near_miss_distance = half_a + half_b + 0.15
                        self._lane_conflict_pair_cache[key] = ConflictMap._pair(
                            lane_conflicts, lane_map[aid], lane_map[bid])[0]
                if self._lane_conflict_pair_cache[key]:
                    lane_conflicts.conflicts[key] = self._lane_conflict_pair_cache[key]
        # Conflict adjacency so the engine visits only movements that
        # actually conflict (identical windows, far fewer interval lookups).
        adjacent = {}
        for aid, bid in lane_conflicts.conflicts:
            adjacent.setdefault(aid, []).append(bid)
            adjacent.setdefault(bid, []).append(aid)
        lane_conflicts.adjacent = adjacent
        self._conflict_engine.map = lane_conflicts
        decisions = self._conflict_engine.decide_batch(requests, now=now)
        self._junction_grants = {
            int(vehicle_id) for vehicle_id, decision in decisions.items()
            if decision.allowed
        }
        # Entry ETAs are predictions. Keep a fresh approach from entering while
        # a committed body physically occupies one of its conflict intervals.
        # Once its rear leaves that interval, compatible traffic may proceed.
        active = [r for r in requests if r.connector_s is not None]
        right_committed = [r for r in requests if r.connector_s is None and r.committed and r.turn == "right"]
        for request in requests:
            if request.connector_s is not None or request.committed:
                continue
            blocked = False
            pool = active + right_committed if request.turn == "right" else active
            for occupant in pool:
                occ_s = occupant.connector_s if occupant.connector_s is not None else 0.0
                if occupant.movement_id == request.movement_id:
                    # Same lane on the same connector forms a platoon; only hold
                    # while the leader is still occupying the entry zone.
                    if occ_s < occupant.vehicle_length + 2.5:
                        blocked = True
                        break
                elif occupant.movement_id.split("@", 1)[0] == request.movement_id.split("@", 1)[0]:
                    # Adjacent sublanes entering the same connector (especially
                    # narrower right turns) must clear the seam funnel safely.
                    # Tight-radius right turns also compress world arc distance
                    # on inner sublanes, so widen and extend lateral stagger.
                    clear_s = 25.0 if request.turn == "right" else occupant.vehicle_length + 2.5
                    if occ_s < clear_s:
                        req_v = live.get(request.vehicle_id)
                        occ_v = live.get(occupant.vehicle_id)
                        if req_v is not None and occ_v is not None and (
                                occupant.connector_s is not None or occ_v.position > req_v.position):
                            req_shift = self._continuous_seam_pose(
                                f"{req_v.arm}_in", req_v.conn_road,
                                req_v.current_lateral_shift)[1]
                            occ_lo = min(occ_v.current_lateral_shift, occ_v.target_lateral_shift)
                            occ_hi = max(occ_v.current_lateral_shift, occ_v.target_lateral_shift)
                            lat_gap = max(occ_lo - req_shift, req_shift - occ_hi, 0.0)
                            margin = 1.2 if request.turn == "right" else 0.2
                            if lat_gap < (self._half_width(req_v) + self._half_width(occ_v) + margin):
                                blocked = True
                                break
                elif occupant.connector_s is not None:
                    if occupant.connector_s < occupant.vehicle_length + 4.5:
                        req_v = live.get(request.vehicle_id)
                        occ_v = live.get(occupant.vehicle_id)
                        if req_v is not None and occ_v is not None and req_v.arm == occ_v.arm:
                            req_pose = self._geometry_roads[f"{req_v.arm}_in"].pose(
                                req_v.approach_end, req_v.current_lateral_shift)
                            occ_pose = self._geometry_roads[occ_v.conn_road].pose(
                                occupant.connector_s, occ_v.current_lateral_shift)
                            dx, dy = occ_pose.x - req_pose.x, occ_pose.y - req_pose.y
                            along = dx * req_pose.tx + dy * req_pose.ty
                            lat = abs(dx * req_pose.ty - dy * req_pose.tx)
                            if (along > -occ_v.length / 2.0 and along < req_v.length / 2.0 + occ_v.length / 2.0 + 3.0
                                    and lat < self._half_width(req_v) + self._half_width(occ_v) + 0.7):
                                blocked = True
                                break
            if blocked:
                self._junction_grants.discard(int(request.vehicle_id))
        denied_ids = (set(decisions) - {str(i) for i in self._junction_grants})
        for vehicle_id in denied_ids:
            vehicle = live.get(vehicle_id)
            if vehicle is not None and vehicle.road.endswith("_in"):
                if vehicle.junction_wait_since is None:
                    vehicle.junction_wait_since = now
        for vehicle_id in self._junction_grants:
            vehicle = live.get(str(vehicle_id))
            if vehicle is not None:
                vehicle.junction_wait_since = None
                if (vehicle.road.endswith("_in") and self._can_enter_lane(vehicle) and
                        vehicle.position + max(0.0, vehicle.speed) * DT >=
                        self._stop_position(vehicle)):
                    vehicle.junction_entry_token = True
        self._dest_groups = None

    @cython.annotation_typing(True)
    def _move(self):
        old_progress: cython.double
        new_progress: cython.double
        new_distance: cython.double
        new_shift: cython.double
        old_shift: cython.double
        road_progress: cython.double
        seam_progress: cython.double
        remaining: cython.double
        crossing_speed: cython.double
        new_scale: cython.double
        half_length: cython.double
        lateral_gap: cython.double
        separation: cython.double
        needed: cython.double
        closing: cython.double
        other_shift: cython.double
        ego_cur: cython.double
        ego_next: cython.double
        lo: cython.double
        hi: cython.double
        remaining_change: cython.double
        vehicle: Vehicle
        ahead: Vehicle
        other: Vehicle
        item: Vehicle
        distance: cython.double
        initial_speed: cython.double
        scale: cython.double
        unconstrained_distance: cython.double
        to_boundary: cython.double
        seam_gap: cython.double
        entry_horizon: cython.double
        predicted_speed: cython.double
        future_time: cython.double
        acceleration: cython.double
        can_cross: cython.bint
        is_in_road: cython.bint
        route_invalid: cython.bint
        committed: cython.bint
        safe_committed: cython.bint

        if self.mode == "safe":
            self._update_body_sweep()
        starting_positions = {v.creation_id: v.position for v in self.vehicles}
        starting_speeds = {v.creation_id: v.speed for v in self.vehicles}
        body_start = ({v.creation_id: (v.position, v.speed, v.lane_change_progress,
                                       self._road_state(v)[0], v.current_lateral_shift,
                                       v.start_lateral_shift, v.target_lateral_shift,
                                       v.lane, v.lane_change_from, v.rear_axle,
                                       v.front_axle_s, v.speed)
                       for v in self.vehicles}
                      if self.mode == "safe" and self.junction_model == "negotiation" else None)
        looking = (self.look_ahead_bodies and self.mode == "safe" and
                   self.junction_model == "negotiation")
        self._box_bodies = self._bodies_by_the_box() if looking else ()
        # GAMA iterates agents in insertion order. Each agent performs its
        # lane choice and movement before the next agent reads its neighbors.
        lane_maps = {}
        self._road_index = {}
        self._exited_this_tick = []
        self._free_idm_cache = {}
        self._neighbor_road_state = {}
        ticks_to_green_end = None
        tick_time = self.cycle * DT
        startup_gate_enabled = {}
        if self.mode == "safe":
            from_startup = self._startup_schedulers
            for arm in ARMS:
                green_for_arm = self._arm_is_green(arm)
                startup_gate_enabled[arm] = green_for_arm
                snapshot = []
                scheduler = from_startup[arm]
                scheduler.reactive = self.reactive_startup
                if (green_for_arm == scheduler.green and
                        (not self.reactive_startup or not scheduler.has_pending)):
                    continue
                if green_for_arm:
                    for item in self.vehicles:
                        if (item.arm == arm and item.road == f"{arm}_in" and
                                item.created_cycle < self.cycle):
                            stop = self._stop_position(item)
                            snapshot.append(StartupVehicle(
                                vehicle_id=item.creation_id,
                                road_id=arm,
                                sublane=item.lane,
                                position=item.position,
                                speed=item.speed,
                                stop_line_position=stop,
                                committed=item.position > stop + 1e-8,
                                occupied=item.occupied,
                                length=item.length,
                                lateral_shift=item.current_lateral_shift,
                                half_width=self._half_width(item),
                                acceleration=item.accel,
                                standstill_gap=item.gap,
                                deceleration=item.decel,
                                signal_queued=item.maneuver != "right",
                            ))
                scheduler.update(tick_time, green_for_arm, snapshot)
        if self.phase in ("LVL", "HDT") and self._yellow <= 0.0:
            # Without a yellow interval vehicles are given perfect foresight of
            # the end of green (legacy behaviour). With a yellow they react
            # to the yellow onset instead (stop-or-go decision).
            if self.train_mode:
                # The policy can change phase immediately after every 50th
                # tick. Keep the stop-line buffer clear at that decision point
                # even when the next action has not been chosen yet.
                ticks_to_green_end = (50 - self.cycle % 50) % 50 + 1
            else:
                # The fixed plan is periodic: remember the next phase change
                # instead of rescanning up to 1000 future ticks every tick.
                cached = getattr(self, "_next_phase_change", None)
                if (cached is not None and cached[1] == self.phase and
                        cached[2] == (self.green_lvl, self.green_hdt, self.all_red) and
                        cached[3] <= self.cycle < cached[0]):
                    ticks_to_green_end = cached[0] - self.cycle
                else:
                    for offset in range(1, 1001):
                        if self._phase(self.cycle + offset) != self.phase:
                            ticks_to_green_end = offset
                            self._next_phase_change = (
                                self.cycle + offset, self.phase,
                                (self.green_lvl, self.green_hdt, self.all_red),
                                self.cycle)
                            break
        # Only a vehicle whose nose has crossed its exit seam can occupy
        # downstream space. Add new arrivals as each vehicle finishes moving.
        dest_groups = {arm: [] for arm in ARMS}
        if self.mode == "safe":
            for item in self.vehicles:
                if item.position - item.connector_end + item.length / 2 > 0.0:
                    dest_groups[item.to_arm].append(item)
            if self.yellow_go_lapse and (
                    self.phase in ("LVL", "HDT") or
                    getattr(self, "signal_plan", "two_phase") == "split_hdt"):
                self._lapse_yellow_go()
            if self._negotiation is not None:
                self._dest_groups = dest_groups
                self._negotiation.step(DT)
            else:
                self._reserve_junction()
        self._dest_groups = dest_groups
        self._leader_by_vid = {}
        for vehicle in self.vehicles:
            pending_entry = self.mode == "gama_2025_6_4" and not vehicle.gama_entered
            if pending_entry:
                road, progress = vehicle.in_road, 0.0
            else:
                road, progress = self._road_state(vehicle)
            self._neighbor_road_state[id(vehicle)] = (road, progress)
            if road not in lane_maps:
                lane_maps[road] = self._new_road_lanes(road)
            if pending_entry:
                continue
            max_lane = max(0, self._lane_count(road, vehicle.kind) - vehicle.occupied)
            if vehicle.lane > max_lane:
                vehicle.lane = max_lane
            entry = (progress, vehicle.creation_id, vehicle)
            footprint = self._footprint(vehicle)
            lanes = lane_maps[road]
            for sub in footprint:
                lanes[sub].append(entry)
            if self.mode == "safe":
                index = self._road_index[road]
                index.entries.append(entry)
                index.counts[progress, vehicle.creation_id] = len(footprint)
        # No queries occur during loading. Sort once before the first lookup;
        # subsequent moves use the normal live insert/pop path.
        for lanes in lane_maps.values():
            for lane in lanes:
                lane.sort()
        for index in self._road_index.values():
            index.entries.sort()
        survivors = []
        moved_ids = set()
        seam_index = (_SeamFollowIndex(self.vehicles)
                      if self.mode == "safe" and self.junction_model == "negotiation" else None)
        for order, vehicle in enumerate(self.vehicles):
            moved_ids.add(id(vehicle))
            old_road, old_progress = self._neighbor_road_state[id(vehicle)]
            is_in_road = old_road.endswith("_in")
            green = self._green_for(vehicle) if is_in_road else True

            # GAMA DrivingSkill.moveAcrossSegments:
            # If distanceToNextPoint < 0.01 at the start of the step, the agent
            # snaps directly to the node (rem = 0.0). If red (!readyToCross),
            # speed is set to 0.0 and movement terminates without lane change.
            stop_position = (vehicle.approach_end if self.mode == "gama_2025_6_4"
                             else self._stop_position(vehicle)) if is_in_road else None
            committed = (is_in_road and vehicle.position > stop_position + 1e-8)
            route_invalid = (self.mode == "safe" and is_in_road and not committed
                             and vehicle.lane != self._route_target_lane(vehicle))
            if not route_invalid:
                vehicle.merge_wait = 0.0
                vehicle.merge_claim_shift = math.nan
            elif vehicle.speed < 1.0:
                vehicle.merge_wait += DT
            if route_invalid:
                # Reserve distance for each remaining sublane change. A through
                # vehicle may enter at the curb, but cannot reach the signal
                # queue until its route corridor is clear.
                remaining_lanes = abs(vehicle.lane - self._route_target_lane(vehicle))
                stop_position -= 12.0 * (remaining_lanes + 1)
                if vehicle.merge_wait >= MERGE_PATIENCE:
                    stop_position = self._release_mutual_merge(vehicle, stop_position)
                    if ((self.quick_lateral or self.heading_cone) and
                            vehicle.wheelbase <= 0.0 and
                            vehicle.lane_change_progress < 1.0 and
                            vehicle.merge_wait >= 2.0 * MERGE_PATIENCE):
                        # A car frozen half-way through its merge, with a
                        # body touching its rear corner in the target lane,
                        # can neither finish the sideways move nor roll on
                        # past its hold point: the approach locked for good
                        # (seed 5, 2,600 veh/h, t = 150 s, 29/11/2026). It
                        # rolls one body length on and finishes the move on
                        # the way; the stop line still holds it.
                        stop_position = max(stop_position, min(
                            self._stop_position(vehicle), vehicle.position + vehicle.length))
                    if vehicle.wheelbase > 0.0:
                        # A long body steers about its rear axle: standing, a
                        # sideways step swings its rear overhang out, and a
                        # body alongside the rear then blocks the merge for
                        # good while the hold point keeps it from rolling (a
                        # through truck and a car beside its tail, both
                        # merging, seed 42000401 x1.3 fixed time: the whole
                        # approach locked, 28/11/2026). A truck that has
                        # waited this long may roll on towards the stop line
                        # and steer over on the move; the stop line still
                        # holds it until it is in its corridor.
                        stop_position = max(stop_position, min(
                            self._stop_position(vehicle), vehicle.position + vehicle.length))
                    if ((vehicle.wheelbase > 0.0 or
                            (self.heading_cone and vehicle.occupied > 1)) and
                            vehicle.merge_wait >= 3.0 * MERGE_PATIENCE and
                            self._stop_position(vehicle) - vehicle.position <= 1.0):
                        # Still not over at the stop line after this
                        # long: it goes on from the sublanes it is in, as
                        # a truck in a shared curb lane does. Standing
                        # there it can neither steer (above) nor roll
                        # (seed 42000306 x1.1 max pressure: 60 s on green,
                        # right turners queued behind it). Cars as well
                        # since they steer only while rolling: one stood
                        # half-way over at the NE line for 10 min, the
                        # approach queue grew to 340 (01/12/2026).
                        self._merge_given_up.add(vehicle.creation_id)
                        self.merges_given_up += 1
                        route_invalid = False
                        stop_position = self._stop_position(vehicle)
            safe_committed = (committed and
                              (self.mode != "safe" or vehicle.junction_entry_token))
            entry_horizon = (max(28.0, vehicle.speed * vehicle.speed / (2.0 * max(1.0, vehicle.decel))
                                 + vehicle.speed * 0.8 + 4.0)
                             if vehicle.speed > 3.0 else max(8.0, vehicle.speed * 2.0 + 2.0))
            denied_entry = (self.mode == "safe" and is_in_road and green and
                            not committed and not vehicle.junction_entry_token and
                            vehicle.creation_id not in self._junction_grants and
                            self._stop_position(vehicle) - vehicle.position <= entry_horizon)
            startup_waiting = False
            if (self.mode == "safe" and is_in_road and green and
                    startup_gate_enabled[vehicle.arm]):
                scheduler = from_startup[vehicle.arm]
                if self.reactive_startup:
                    startup_waiting = scheduler.is_pending(vehicle.creation_id)
                else:
                    release_time = scheduler.release_time(vehicle.creation_id)
                    startup_waiting = release_time is not None and release_time > tick_time
            if (self.mode == "safe" and is_in_road and not committed and
                    startup_gate_enabled.get(vehicle.arm, False) and
                    # A vehicle created this tick is not in the scheduler's
                    # snapshot yet; it arrives at speed and is not a member
                    # of the standing queue the gate releases.
                    vehicle.created_cycle < self.cycle and startup_waiting):
                # Startup gating applies only to the onset queue recorded by
                # the arm scheduler. Keep the vehicle at its existing position
                # before integrating acceleration or distance.
                vehicle.speed = 0.0
                self._free_idm_cache.pop(id(vehicle), None)
                survivors.append(vehicle)
                continue
            if (is_in_road and not green and not committed and not route_invalid
                    and stop_position - vehicle.position < 0.01 and
                    (not self.feasible_braking or vehicle.speed <= self.max_decel * DT)):
                # The vehicle is at the stop point. Keep its lane-map entry at
                # the actual position so later vehicles see the same gap.
                vehicle.speed = 0.0
                self._free_idm_cache.pop(id(vehicle), None)
                survivors.append(vehicle)
                continue

            self._neighbors_reuse = None
            lane_decision = self._choose_lane(vehicle, lane_maps)
            move_lane = vehicle.lane
            reuse = self._neighbors_reuse
            body_shift = None
            if self.mode == "safe":
                lane_centre = (vehicle.lane + (vehicle.occupied - 1) / 2.0) * SUBLANE_WIDTH
                if abs(vehicle.current_lateral_shift - lane_centre) > 1e-6:
                    body_shift = vehicle.current_lateral_shift
            if body_shift is not None:
                # Between sublanes, the gap at the body's actual position governs.
                leader, gap, _, _ = self._neighbors(
                    vehicle, vehicle.lane, lane_maps, shift=body_shift)
                if vehicle.lane_change_progress < 1.0 and vehicle.lane_change_from >= 0:
                    # A lane change under way also follows the body ahead in
                    # the sublanes it is moving into (the stricter of the two
                    # leaders, by IDM). Without this a change held back by a
                    # body standing ahead in the target lane rode on in the
                    # old sublanes up alongside that body and froze half-way
                    # there, straddling the right-turn corridor for a whole
                    # red (a through motorbike, seed 42000306 x1.1,
                    # 28/11/2026). Bodies already alongside (negative gap) are
                    # left to the lateral sweep check, as before.
                    target_leader, target_gap, _, _ = self._neighbors(
                        vehicle, vehicle.lane, lane_maps,
                        shift=vehicle.target_lateral_shift)
                    if (target_leader is not None and target_leader is not leader and
                            target_gap >= 0.0 and
                            (leader is None or
                             self._idm(vehicle, target_gap, target_leader.speed,
                                       self._road_jam_gap(vehicle, target_leader, target_gap)) <
                             self._idm(vehicle, gap, leader.speed,
                                       self._road_jam_gap(vehicle, leader, gap)))):
                        leader, gap = target_leader, target_gap
            elif reuse is not None and reuse[0] is vehicle and reuse[1] == vehicle.lane:
                leader, gap, _, _ = reuse[2]
            else:
                leader, gap, _, _ = self._neighbors(vehicle, vehicle.lane, lane_maps)
            if (self.dynamic_filtering and vehicle.wheelbase > 0.0 and
                    old_road in (vehicle.conn_road, vehicle.out_road)):
                rejoining, exit_gap = self._exit_rejoining_leader(vehicle, gap)
                if rejoining is not None:
                    leader, gap = rejoining, exit_gap
            if safe_committed and not green and (leader is None or leader.road != old_road):
                # A vehicle whose front crossed the stop line on green must
                # clear the approach during all-red. Connector conflicts are
                # handled separately; they must not trap it on the stop line.
                leader, gap = None, math.inf
            seam_cell = None
            if seam_index is not None and (is_in_road or old_road == vehicle.conn_road):
                # Keep following a same-approach body across the stop-line
                # seam, even when it takes another connector. Those paths
                # share the first metres of the junction and only diverge
                # after their bodies have cleared one another.
                own_pose = None
                seam_cell = math.floor(vehicle.position / SEAM_FOLLOW_DISTANCE)
                for candidate in seam_index.by_arm[vehicle.arm][seam_cell]:
                    ahead = self.vehicles[candidate]
                    if (ahead.position <= vehicle.position or
                            ahead.position - vehicle.position > SEAM_FOLLOW_DISTANCE):
                        continue
                    seam_gap = (ahead.position - vehicle.position -
                                (ahead.length + vehicle.length) / 2.0)
                    if is_in_road and ahead.road == ahead.conn_road and ahead.wheelbase > 0.0:
                        seam_gap -= ahead.body_sweep
                    # A candidate can replace the leader only at a strictly smaller gap.
                    # Test that distance before computing poses and divergence zones.
                    if seam_gap >= gap and (
                            ahead.conn_road == vehicle.conn_road or
                            (vehicle.occupied == ahead.occupied == 1 and
                             not vehicle.evading and not ahead.evading)):
                        continue
                    if ahead.road == old_road:
                        lateral = abs(ahead.current_lateral_shift -
                                      vehicle.current_lateral_shift)
                    else:
                        # Lateral shifts are road-local (each connector has
                        # its own origin), so across the seam the sideways
                        # separation is measured in the plane. Comparing raw
                        # shifts made a vehicle beside this one a "leader"
                        # with a negative gap: a stop from speed in one tick.
                        if own_pose is None:
                            own_pose = self._geometry_roads[old_road].pose(
                                old_progress, vehicle.current_lateral_shift)
                        ahead_road, ahead_progress = self._road_state(ahead)
                        if ahead.wheelbase > 0.0:
                            # Long rigid body: its rear may still be right
                            # ahead while its centre has turned away.
                            ahead_poses = [Pose(x, y, tx, ty, 0.0, 0.0) for x, y, tx, ty
                                           in self._body_axis_points(ahead)]
                        else:
                            ahead_poses = [self._geometry_roads[ahead_road].pose(
                                ahead_progress, ahead.current_lateral_shift)]
                        lateral = min(abs((ahead_pose.y - own_pose.y) * own_pose.tx -
                                          (ahead_pose.x - own_pose.x) * own_pose.ty)
                                      for ahead_pose in ahead_poses)
                    if lateral >= self._interaction_reach(
                            vehicle, ahead, ahead.position, vehicle.position):
                        continue
                    if ahead.conn_road != vehicle.conn_road:
                        own_band = self._negotiation._band_path(
                            vehicle, vehicle.conn_road,
                            old_road == vehicle.conn_road)
                        lead_band = self._negotiation._band_path(
                            ahead, ahead.conn_road,
                            ahead.road == ahead.conn_road)
                        diverging = self._negotiation.zone_map.zones(
                            own_band, lead_band)
                        if not any(z.kind == "diverge" and
                                   vehicle.position + vehicle.length / 2 -
                                   vehicle.approach_end <= z.a_out and
                                   ahead.position - ahead.length / 2 -
                                   ahead.approach_end <= z.b_out
                                   for z in diverging):
                            continue
                    if ((ahead.wheelbase > 0.0 or vehicle.wheelbase > 0.0) and
                            ahead.position <= vehicle.position + vehicle.length / 2.0):
                        # Beside a long body, not behind it: the other
                        # centre is still alongside (see the seam targets in
                        # junction_negotiation).
                        continue
                    if seam_gap < gap:
                        leader, gap = ahead, seam_gap
            if (seam_index is not None and old_road == vehicle.conn_road and
                    vehicle.wheelbase <= 0.0 and self.body_gap_turns and
                    self.roads[old_road].get("turn") in self.body_gap_turns):
                leader, gap = self._tight_turn_leader(vehicle, old_progress, leader, gap)
            beside = None
            if (looking and vehicle.maneuver == "left" and old_road != vehicle.out_road and
                    ((vehicle.occupied > 1 and
                      self.left_corridor_lanes.get(vehicle.arm, 1) > 1) or
                     (self.inner_rider_check and
                      (vehicle.occupied == 1 or vehicle.wheelbase > 0.0)))):
                leader, gap, beside = self._heavy_turn_leader(vehicle, leader, gap)
            vehicle.leading_distance = gap
            if beside is not None and vehicle.speed < 0.5:
                leader = beside               # it stands and waits for the one beside it
            if leader is not None:
                self._leader_by_vid[vehicle.creation_id] = leader.creation_id
            vehicle.leading_heavy = leader is not None and leader.wheelbase > 0.0
            vehicle.leading_from = (vehicle.road, vehicle.position)
            vehicle.leading_speed = leader.speed if leader else 0.0
            # Route progress is measured on the road's reference line; on a
            # curved connector a shifted sublane covers ``scale`` physical
            # metres per metre of progress. Speeds stay physical.
            scale = self._path_scale(vehicle)
            on_road = old_road.endswith(("_in", "_out"))
            jam = (self._road_jam_gap(vehicle, leader, gap)
                   if self.mode == "safe" and leader is not None and
                   (on_road or leader.road.endswith("_out")) else None)
            acceleration = (lane_decision.acceleration if self.mode == "gama_2025_6_4"
                            else self._idm(vehicle, gap * scale,
                                           leader.speed if leader else 0.0, jam))
            if beside is not None:
                # Fall back behind it, 1 m/s slower, with a light touch of the brake.
                acceleration = min(acceleration,
                                   -2.0 if vehicle.speed > beside.speed - 1.0 else 0.0)
            sweep_ahead = ()
            if (self.mode == "safe" and old_road.endswith(("_in", "_out")) and
                    (vehicle.lane_change_progress < 1.0 or vehicle.dynamic_lateral) and
                    self._road_index is not None):
                # Bodies beside the target band that the sideways move still
                # overlaps: brake for them as for the leader, to the road
                # guard's clearance (see the clamp below).
                sweep_ahead = self._sweep_bodies_ahead(vehicle, old_road, old_progress)
                for bumper, other in sweep_ahead:
                    if other is leader:
                        continue
                    if self.consistent_jam_gap:
                        acceleration = min(acceleration, self._idm(
                            vehicle, bumper * scale, other.speed,
                            self._road_jam_gap(vehicle, other, bumper)))
                        continue
                    other_clearance = max(self.standstill_clearance, vehicle.gap, other.gap)
                    if other.speed >= vehicle.speed and 0.0 <= bumper < other_clearance:
                        other_clearance = bumper
                    acceleration = min(acceleration, self._idm(
                        vehicle, (bumper - (other_clearance - vehicle.gap)) * scale,
                        other.speed))
            # A motorcycle can otherwise arrive at full speed behind a moving
            # leader that is itself closing on a standing queue. Use the
            # leader's own indexed lane lookup (one additional neighbor query,
            # not a scan of the traffic) to add an IDM response to that queue.
            # The ordinary immediate-leader IDM and the safety clamps below
            # remain in force.
            if (self.queue_anticipation and self.mode == "safe" and
                    vehicle.kind == "motorbike" and is_in_road):
                acceleration = self._queue_anticipation_acceleration(
                    vehicle, leader, gap, scale, lane_maps, old_road, is_in_road,
                    acceleration)
            if (self.queue_anticipation and self.look_ahead_bodies and
                    self.mode == "safe" and is_in_road and
                    leader is not None and leader.speed >= 1.0 and
                    vehicle.speed > self.LOOK_PAST_SPEED):
                acceleration = self._look_past_leader(
                    vehicle, leader, old_road, old_progress, scale, acceleration)
            junction_stop = (self._junction_stop.get(vehicle.creation_id)
                             if self._negotiation is not None else None)
            if junction_stop is not None:
                # Yield to a junction foe: approach the stop point before the
                # conflict zone with the ordinary IDM (SUMO adaptToJunctionLeader).
                junction_stop, junction_obstacle_speed = junction_stop
                junction_room = junction_stop - (vehicle.position + vehicle.length / 2.0)
                acceleration = min(acceleration, self._idm(
                    vehicle, max(0.0, junction_room) * scale + vehicle.gap,
                    junction_obstacle_speed))
            in_the_way = None
            if looking and vehicle.speed > self.LOOK_SPEED and vehicle.wheelbase <= 0.0:
                look = (vehicle.speed * vehicle.headway +
                        vehicle.speed * vehicle.speed / (2.0 * vehicle.decel) + 2.0) / scale
                if (old_road == vehicle.conn_road or
                        (is_in_road and (green or committed) and
                         vehicle.approach_end - vehicle.position < look) or
                        (old_road == vehicle.out_road and
                         vehicle.position - vehicle.connector_end < 15.0)):
                    in_the_way = self._body_in_the_way(vehicle, look, scale)
                    if in_the_way is not None:
                        acceleration = min(acceleration, in_the_way[0])
            # Half-way through a change of sublane, a rider whose sideways
            # position would land outside its connector waits at the line
            # until the change is over (standing, it can still walk the bike
            # over): a rider merging out of the right-turn corridor, held at
            # 29 % of its change by a body beside it, crossed the SE stop
            # line and rode the connector and the NW exit over the curb
            # (seed 2, x1.3, 01/12/2026). Cars and trucks steer only while
            # rolling, so holding them could lock them at the line.
            offband_entry = False
            if (self.mode == "safe" and is_in_road and not committed and
                    vehicle.occupied == 1 and vehicle.lane_change_progress < 1.0 and
                    self._stop_position(vehicle) - vehicle.position <= entry_horizon):
                conn_shift = self._continuous_seam_pose(
                    vehicle.in_road, vehicle.conn_road, vehicle.current_lateral_shift)[1]
                half_band = (vehicle.occupied - 1) / 2.0 * SUBLANE_WIDTH
                conn_lanes = self._lane_count(vehicle.conn_road, vehicle.kind)
                offband_entry = not (half_band - 0.2 <= conn_shift <=
                                     (conn_lanes - 1) * SUBLANE_WIDTH - half_band + 0.2)
            v_ticks_to_green_end = ticks_to_green_end
            if (v_ticks_to_green_end is not None and is_in_road and
                    getattr(self, "signal_plan", "two_phase") == "split_hdt"):
                if vehicle.maneuver == "right":
                    v_ticks_to_green_end = None
                else:
                    rem_s = self._green_remaining_for(vehicle.arm, vehicle.maneuver)
                    v_ticks_to_green_end = (max(1, int(round(rem_s / DT)))
                                            if rem_s is not None else None)
            must_hold_at_stop = (
                self.mode == "safe" and is_in_road and not committed and
                (route_invalid or denied_entry or not green or offband_entry or (
                    v_ticks_to_green_end is not None and
                    vehicle.position + max(0.0, vehicle.speed) * (DT * v_ticks_to_green_end) +
                    0.5 * vehicle.accel * (DT * v_ticks_to_green_end) ** 2 < vehicle.approach_end
                ))
            )
            if must_hold_at_stop:
                stop_gap = max(0.0, stop_position - vehicle.position)
                if stop_gap <= entry_horizon:
                    stop_accel = self._idm(vehicle, stop_gap + vehicle.gap, 0.0)
                    if stop_gap > 0.5:
                        # Comfortable braking where it suffices, but never less
                        # than the stop needs: a floor below the kinematic
                        # requirement left residual speed at the hold point,
                        # which the position guard then removed in one tick.
                        needed = vehicle.speed * vehicle.speed / (2.0 * stop_gap)
                        floor = min(self.max_decel,
                                    max(vehicle.decel * 1.4, 4.2, 1.1 * needed))
                        stop_accel = max(-floor, stop_accel)
                    acceleration = min(acceleration, stop_accel)
            if (self.feasible_braking and self.mode == "safe" and is_in_road and
                    committed and not safe_committed and not green and vehicle.speed > 0.0):
                # Past its stop point but still before the line without
                # permission to go (it could not stop earlier): it stops now.
                acceleration = -self.max_decel
            initial_speed = vehicle.speed
            predicted_speed = initial_speed + acceleration * DT
            pending_entry = self.mode == "gama_2025_6_4" and not vehicle.gama_entered
            if pending_entry and predicted_speed <= 0:
                # GAMA's newSpeed==0 gate runs before on_entering_new_road and
                # register(), leaving current_road nil for this tick.
                vehicle.speed = 0.0
                survivors.append(vehicle)
                continue
            if pending_entry:
                vehicle.road = old_road
                if lane_decision.lane != vehicle.lane:
                    vehicle.lane = lane_decision.lane
                    shift = (vehicle.lane + (vehicle.occupied - 1) / 2.0) * SUBLANE_WIDTH
                    vehicle.current_lateral_shift = shift
                    vehicle.start_lateral_shift = vehicle.target_lateral_shift = shift
                    vehicle.lane_change_progress = 1.0
                    vehicle.lane_change_from = -1
                    vehicle.dynamic_lateral = False
                vehicle.gama_entered = True
                self._neighbor_road_state[id(vehicle)] = (old_road, old_progress)
                spawn_entry = (old_progress, vehicle.creation_id, vehicle)
                for sub in self._footprint(vehicle):
                    bisect.insort(lane_maps[old_road][sub], spawn_entry)
            if predicted_speed < 0:
                distance = -0.5 * initial_speed * initial_speed / acceleration
                vehicle.speed = 0.0
            else:
                distance = initial_speed * DT + 0.5 * acceleration * DT * DT
                vehicle.speed = predicted_speed
            if self.curve_kinematics_fix:
                # The scale of this very step, now that its length is known.
                scale = self._path_scale(vehicle, distance)
            distance /= scale
            unconstrained_distance = distance
            # Shortest distance of this step under the emergency deceleration.
            shortest = 0.0
            if self.feasible_braking and self.mode == "safe":
                if initial_speed >= self.max_decel * DT:
                    shortest = initial_speed * DT - 0.5 * self.max_decel * DT * DT
                else:
                    shortest = 0.5 * initial_speed * initial_speed / self.max_decel
                shortest = min(distance, shortest / scale)
            # The safety resolver is a final guard, not a way to brake by
            # moving a vehicle backwards. Preserve the required link clearance
            # during forward motion, including connector-to-exit approaches.
            # ``firm_distance``: the part of the limit set by obstacles that are
            # not pulling away (slower than this vehicle, standing, stop
            # points). Behind a body that is faster, the vehicle may not move
            # further than the limit this tick, but it only brakes as hard as
            # it can; the gap opens on its own (see the speed update below).
            firm_distance = distance
            if self.mode == "safe" and math.isfinite(gap):
                room = gap + self._leader_advance(leader, old_road, moved_ids)
                clearance = 0.0
                if leader is not None:
                    clearance = max(self.standstill_clearance, vehicle.gap, leader.gap)
                    if leader.speed >= vehicle.speed and 0.0 <= gap < clearance:
                        # An opening gap (the leader is not slower) is held,
                        # not restored to the full clearance within one tick:
                        # behind a faster rider that had just moved in 0.1 m
                        # ahead, that stopped the follower from 9-11 m/s in
                        # one tick (30/11/2026 audit). The road guard leaves
                        # such a pair alone too (_resolve_road_conflicts).
                        clearance = max(0.0, gap)
                if leader is not None and (old_road.endswith(("_in", "_out")) or
                                           leader.road.endswith("_out")):
                    room -= clearance
                distance = min(distance, max(0.0, room))
                if leader is None or leader.speed < initial_speed:
                    firm_distance = min(firm_distance, max(0.0, room))
                if (leader is not None and leader.road == old_road and
                        old_road.endswith(("_in", "_out")) and
                        abs(vehicle.current_lateral_shift - leader.current_lateral_shift) <
                        vehicle.half_width + leader.half_width + LATERAL_CLEARANCE):
                    # The same distance the road guard (``road_safety_corrections``)
                    # measures: centre progress minus half lengths. The lane-map gap
                    # can read a few cm more (a wide leader offset to one side),
                    # which let a follower close in and be pushed back.
                    lead_p = self._road_state(leader)[1] + self._leader_advance(
                        leader, old_road, moved_ids)
                    body_room = (lead_p - old_progress - (vehicle.length + leader.length) / 2.0
                                 - clearance)
                    distance = min(distance, max(0.0, body_room))
                    if leader.speed < initial_speed:
                        firm_distance = min(firm_distance, max(0.0, body_room))
                elif (self.mode == "safe" and leader is not None and
                      leader.road == old_road and old_road.endswith(("_in", "_out"))):
                    # A faster vehicle claiming this band from an adjacent lane
                    # must not mask a slower physical body right behind it.
                    for other in self._nearby(old_road, old_progress,
                                              old_progress + distance + 15.0):
                        if other is vehicle or other.road != old_road:
                            continue
                        if (abs(vehicle.current_lateral_shift - other.current_lateral_shift) >=
                                vehicle.half_width + other.half_width + LATERAL_CLEARANCE):
                            continue
                        other_p = self._road_state(other)[1]
                        other_gap = other_p - old_progress - (vehicle.length + other.length) / 2.0
                        if other_gap < -1e-6:
                            continue
                        other_clear = max(self.standstill_clearance, vehicle.gap, other.gap)
                        if other.speed >= vehicle.speed and other_gap < other_clear:
                            other_clear = max(0.0, other_gap)
                        lead_p = other_p + self._leader_advance(other, old_road, moved_ids)
                        body_room = (lead_p - old_progress - (vehicle.length + other.length) / 2.0
                                     - other_clear)
                        distance = min(distance, max(0.0, body_room))
                        if other.speed < initial_speed:
                            firm_distance = min(firm_distance, max(0.0, body_room))
            if sweep_ahead and self.mode == "safe":
                # Half-way through a sideways move: hold the road guard's
                # clearance to every body the move overlaps, so the guard
                # never has to push the vehicle back (seed 2, t = 122 s: a
                # rider 0.1 m too close to a standing rider beside its target
                # band, 30/11/2026).
                for bumper, other in sweep_ahead:
                    other_clearance = max(self.standstill_clearance, vehicle.gap, other.gap)
                    if other.speed >= vehicle.speed and 0.0 <= bumper < other_clearance:
                        other_clearance = bumper  # opening gap: held
                    sweep_room = max(0.0, bumper + self._leader_advance(
                        other, old_road, moved_ids) - other_clearance)
                    distance = min(distance, sweep_room)
                    if other.speed < initial_speed:
                        firm_distance = min(firm_distance, sweep_room)
            if junction_stop is not None:
                # Hard guard: the front never passes the junction stop point.
                junction_room = max(0.0, junction_stop - (vehicle.position + vehicle.length / 2.0)
                                    + junction_obstacle_speed * DT)
                if distance > junction_room + 1e-9:
                    distance = firm_distance = max(junction_room, shortest)
                    vehicle.speed = max(0.0, min(
                        vehicle.speed, 2.0 * distance * scale / DT - initial_speed))
                    self._negotiation.hard_caps += 1
            if in_the_way is not None:
                room = in_the_way[1] + in_the_way[2] * DT / scale
                if distance > room + 1e-9:
                    distance = firm_distance = max(room, shortest)
                    vehicle.speed = max(0.0, min(
                        vehicle.speed, 2.0 * distance * scale / DT - initial_speed))
                    self.look_ahead_caps += 1
            if (route_invalid and vehicle.position <= stop_position <
                    vehicle.position + distance):
                distance = firm_distance = max(0.0, stop_position - vehicle.position)
                if shortest > distance:
                    distance = firm_distance = shortest
                    vehicle.speed = max(0.0, min(
                        vehicle.speed, 2.0 * distance * scale / DT - initial_speed))
                else:
                    vehicle.speed = 0.0
            if distance < shortest - 1e-12:
                distance = firm_distance = shortest
                self.infeasible_stops += 1
            boundary = (vehicle.approach_end if is_in_road else
                        vehicle.connector_end if old_road not in
                        (vehicle.out_road,) else vehicle.route_end)
            to_boundary = boundary - vehicle.position
            can_cross = ((green or safe_committed or
                          (self.mode == "safe" and vehicle.junction_entry_token)) and
                         (safe_committed or self._can_enter_lane(vehicle)) and
                         (self.mode != "safe" or committed or
                          vehicle.junction_entry_token or
                          vehicle.creation_id in self._junction_grants)
                         if is_in_road else True)
            if offband_entry and can_cross:
                to_line = max(0.0, self._stop_position(vehicle) - vehicle.position)
                # Unless it can no longer stop comfortably before the line.
                can_cross = vehicle.speed ** 2 > 2.0 * max(4.2, 1.4 * vehicle.decel) * to_line
            if (self.mode == "safe" and is_in_road and vehicle.maneuver == "right"
                    and vehicle.position + vehicle.length / 2 < vehicle.approach_end):
                to_line = max(0.0, self._stop_position(vehicle) - vehicle.position)
                # Nor with hard braking (the negotiator's brake-through rule):
                # a right turner at 2-4 m/s half a metre before the line was
                # otherwise stopped on it in one tick (30/11/2026 audit).
                cannot_stop_before_line = vehicle.junction_entry_token and (
                    (vehicle.speed >= 4.0 and vehicle.speed ** 2 /
                     (2.0 * max(1.0, vehicle.decel)) >= to_line) or
                    vehicle.speed ** 2 > 2.0 * max(4.2, 1.4 * vehicle.decel) * to_line)
                can_cross = can_cross and (
                    cannot_stop_before_line or self._destination_has_room(vehicle))
            # Hold the stop-line buffer clear before a fixed phase ends or a
            # training decision can switch phase. This avoids a red-phase
            # rollback when downstream traffic blocks entry.
            future_time = (DT * max(0, v_ticks_to_green_end - 1)
                           if v_ticks_to_green_end is not None else 0.0)
            reachable_before_red = (distance + max(0.0, vehicle.speed) * future_time +
                                    0.5 * vehicle.accel * future_time * future_time)
            cannot_clear_before_red = (self.mode == "safe" and v_ticks_to_green_end is not None and
                not committed and
                (not can_cross or reachable_before_red < to_boundary))
            if (is_in_road and cannot_clear_before_red and
                    vehicle.position <= stop_position < vehicle.position + distance):
                distance = stop_position - vehicle.position
                if shortest > distance:
                    distance = firm_distance = shortest
                    vehicle.speed = max(0.0, min(
                        vehicle.speed, 2.0 * distance * scale / DT - initial_speed))
                else:
                    vehicle.speed = 0.0
                vehicle.junction_entry_token = False
            # (22/12/2026) A vehicle that brakes to a stop just past the end of its road
            # crosses it too. It used to be moved over the line without the change of
            # sideways origin: on the NW left turn (origins 4 m apart) a rider jumped 4 m
            # into the path of the U-turns, and the pair stood there for good.
            stops_past_the_end = self.mode == "safe" and predicted_speed <= 0 < distance
            if (can_cross and boundary < vehicle.route_end and
                    distance >= to_boundary and (predicted_speed > 0 or stops_past_the_end)):
                # GAMA reaches the node using the predicted old-road speed,
                # then enters the new road, evaluates MOBIL lane choice, and
                # computes IDM with the new road's parameters.
                if stops_past_the_end:
                    if self.feasible_braking:
                        acceleration = max(acceleration, -self.max_decel)
                    acceleration = min(acceleration, -1e-6)
                    left_speed = math.sqrt(max(0.0, initial_speed * initial_speed +
                                               2.0 * acceleration * to_boundary * scale))
                    remaining = min(DT, max(0.0, DT - (initial_speed - left_speed) /
                                            -acceleration))
                else:
                    remaining = min(DT, max(0.0, DT - to_boundary * scale / predicted_speed))
                pre_transition_speed = initial_speed
                pre_transition_lane = vehicle.lane
                old_entry = (old_progress, vehicle.creation_id, vehicle)
                for sub in self._footprint(vehicle):
                    entries = lane_maps[old_road][sub]
                    index = bisect.bisect_left(entries, old_entry)
                    if index < len(entries) and entries[index] == old_entry:
                        entries.pop(index)
                if is_in_road:
                    if not self._movement_is_green(vehicle.arm, vehicle.maneuver):
                        if self._movement_is_yellow(vehicle.arm, vehicle.maneuver):
                            self.entries_during_yellow += 1
                        elif self.mode == "safe" and vehicle.maneuver == "right":
                            self.permitted_right_on_red_entries += 1
                        else:
                            self.entries_during_red += 1
                    self.stopline_crossings[vehicle.arm] += 1
                    vehicle.road = vehicle.conn_road
                else:
                    vehicle.road = vehicle.out_road
                next_road = vehicle.road
                vehicle.lane = self._mapped_lane(vehicle, vehicle.lane, old_road, next_road)
                if self.mode == "gama_2025_6_4":
                    seam_progress = 0.0
                    new_shift = (vehicle.lane + (vehicle.occupied - 1) / 2.0) * SUBLANE_WIDTH
                else:
                    seam_progress, new_shift = self._continuous_seam_pose(
                        old_road, next_road, vehicle.current_lateral_shift)
                    new_shift = self._regular_shift(next_road, vehicle.occupied, new_shift)
                    # Polyline seams may place the projected point slightly
                    # behind the boundary; never move the vehicle backwards.
                    seam_progress = max(0.0, seam_progress,
                                        vehicle.position - boundary)
                    vehicle.seam_from_road = old_road
                    vehicle.seam_to_road = next_road
                    vehicle.seam_progress = seam_progress
                    vehicle.seam_shift = new_shift
                vehicle.position = boundary + seam_progress
                vehicle.current_lateral_shift = new_shift
                vehicle.start_lateral_shift = new_shift
                vehicle.lane_change_from = -1
                vehicle.dynamic_lateral = False
                if self.mode == "gama_2025_6_4":
                    vehicle.target_lateral_shift = new_shift
                    vehicle.lane_change_progress = 1.0
                else:
                    min_shift = ((vehicle.occupied - 1) / 2.0) * SUBLANE_WIDTH
                    max_shift = (self._lane_count(next_road, vehicle.kind) - 1 - (vehicle.occupied - 1) / 2.0) * SUBLANE_WIDTH
                    lane_centre = (vehicle.lane + (vehicle.occupied - 1) / 2.0) * SUBLANE_WIDTH
                    swing = (vehicle.wheelbase > 0.0 and next_road == vehicle.conn_road and
                             vehicle.maneuver == "right" and abs(new_shift - lane_centre) > 0.3)
                    if new_shift < min_shift - 0.05 or new_shift > max_shift + 0.05 or swing:
                        vehicle.target_lateral_shift = lane_centre
                        vehicle.lane_change_progress = 0.0
                        vehicle.lateral_duration = max(0.8, abs(vehicle.target_lateral_shift - new_shift) / 1.8)
                    else:
                        vehicle.target_lateral_shift = new_shift
                        vehicle.lane_change_progress = 1.0
                if next_road not in lane_maps:
                    lane_maps[next_road] = self._new_road_lanes(next_road)
                self._neighbor_road_state[id(vehicle)] = (next_road, seam_progress)
                self._free_idm_cache.pop(id(vehicle), None)
                new_entry = (seam_progress, vehicle.creation_id, vehicle)
                for sub in self._footprint(vehicle):
                    bisect.insort(lane_maps[next_road][sub], new_entry)
                if self.mode == "gama_2025_6_4":
                    # GAMA reaches the node without storing old-road's full-step
                    # predicted speed; new-road IDM starts from the stored speed.
                    vehicle.speed = pre_transition_speed
                new_lane_decision = self._choose_lane(vehicle, lane_maps)
                new_leader, new_gap, _, _ = self._neighbors(
                    vehicle, vehicle.lane, lane_maps,
                    shift=(vehicle.current_lateral_shift if self.mode == "safe" else None))
                vehicle.leading_distance = new_gap
                vehicle.leading_speed = new_leader.speed if new_leader else 0.0
                crossing_gap = new_gap if new_leader else math.inf
                new_acceleration = (new_lane_decision.acceleration
                                    if self.mode == "gama_2025_6_4" else self._idm(
                                        vehicle, crossing_gap,
                                        new_leader.speed if new_leader else 0.0))
                if stops_past_the_end:
                    new_acceleration = min(new_acceleration, acceleration)
                if self.mode == "gama_2025_6_4":
                    transition = transition_at_node(
                        speed=pre_transition_speed,
                        old_road_acceleration=acceleration,
                        distance_to_node=to_boundary,
                        remaining_time=DT,
                        dt=DT,
                        new_road_acceleration=new_acceleration,
                        current_lane=vehicle.lane,
                        num_lanes_occupied=vehicle.occupied,
                        new_road_num_lanes=self._lane_count(next_road, vehicle.kind))
                    if not transition.crossed:
                        vehicle.position = boundary
                        vehicle.road = old_road
                        vehicle.speed = 0.0
                        vehicle.lane = pre_transition_lane
                        new_entry = (0.0, vehicle.creation_id, vehicle)
                        for sub in self._footprint(vehicle):
                            entries = lane_maps[next_road][sub]
                            index = bisect.bisect_left(entries, new_entry)
                            if index < len(entries) and entries[index] == new_entry:
                                entries.pop(index)
                        self._neighbor_road_state[id(vehicle)] = (old_road, old_progress)
                        restored_entry = (old_progress, vehicle.creation_id, vehicle)
                        for sub in self._footprint(vehicle):
                            bisect.insort(lane_maps[old_road][sub], restored_entry)
                        survivors.append(vehicle)
                        continue
                    else:
                        new_distance = transition.new_road_distance
                        vehicle.speed = transition.stored_speed
                else:
                    # Speed at the seam: the old road's acceleration acts only
                    # until the boundary is reached. Using the full-step
                    # ``predicted_speed`` here applied it twice (up to 2x
                    # a_max across every road seam).
                    crossing_speed = max(0.0, initial_speed +
                                         acceleration * (DT - remaining))
                    if crossing_speed + new_acceleration * remaining < 0:
                        new_distance = -0.5 * crossing_speed * crossing_speed / new_acceleration
                        vehicle.speed = 0.0
                    else:
                        new_distance = (crossing_speed * remaining +
                                        0.5 * new_acceleration * remaining * remaining)
                        vehicle.speed = max(0.0, crossing_speed +
                                            new_acceleration * remaining)
                new_scale = self._path_scale(vehicle, new_distance)
                new_distance /= new_scale
                unconstrained_new_distance = new_distance
                if self.mode == "safe" and math.isfinite(new_gap):
                    new_distance = min(new_distance, max(0.0, new_gap))
                    if self.feasible_braking and new_distance < unconstrained_new_distance:
                        # Shortest distance over what is left of the step.
                        if crossing_speed >= self.max_decel * remaining:
                            shortest = (crossing_speed * remaining -
                                        0.5 * self.max_decel * remaining * remaining)
                        else:
                            shortest = 0.5 * crossing_speed * crossing_speed / self.max_decel
                        shortest = min(shortest / new_scale, unconstrained_new_distance)
                        if new_distance < shortest:
                            new_distance = shortest
                            self.infeasible_stops += 1
                if (self.mode == "safe" and remaining > 0 and
                        new_distance < unconstrained_new_distance - 1e-9):
                    vehicle.speed = min(vehicle.speed, max(
                        0.0, 2.0 * new_distance * new_scale / remaining - crossing_speed))
                vehicle.position += max(0.0, new_distance)
                curr_entry = (seam_progress, vehicle.creation_id, vehicle)
                for sub in self._footprint(vehicle):
                    entries = lane_maps[next_road][sub]
                    index = bisect.bisect_left(entries, curr_entry)
                    if index < len(entries) and entries[index] == curr_entry:
                        entries.pop(index)
                final_progress = seam_progress + new_distance
                final_entry = (final_progress, vehicle.creation_id, vehicle)
                for sub in self._footprint(vehicle):
                    bisect.insort(lane_maps[next_road][sub], final_entry)
                self._neighbor_road_state[id(vehicle)] = (next_road, final_progress)
                new_road, new_entry = next_road, final_entry
            else:
                if distance < unconstrained_distance - 1e-9:
                    capped = 2.0 * distance * scale / DT - initial_speed
                    if firm_distance > distance + 1e-9:
                        # Held back only by a body pulling away: brake at most
                        # with the emergency deceleration (a stop from 9 m/s in
                        # one tick behind a faster rider that cut in, 30/11).
                        capped = max(capped, initial_speed - self.max_decel * DT)
                    vehicle.speed = min(vehicle.speed, max(0.0, capped))
                hold_from = vehicle.position
                vehicle.position += max(0.0, distance)
                if is_in_road and not can_cross and vehicle.position > stop_position:
                    # ``stop_position`` may be a merge buffer upstream of the
                    # line; a vehicle already beyond it holds where it is.
                    held = max(hold_from, stop_position)
                    if self.feasible_braking and self.mode == "safe":
                        # It overshoots its stop point if it cannot stop there. Without
                        # a signal its nose never passes the line; with one it may (an
                        # entry grant taken back in the last metre used to stop a
                        # rider from 4.8 m/s in one step, 23/12/2026).
                        nose = 0.0 if green else vehicle.length / 2.0
                        held = min(vehicle.position, max(held, min(
                            hold_from + shortest, max(
                                hold_from, vehicle.approach_end - nose - 1e-6))))
                    vehicle.speed = (max(0.0, min(vehicle.speed, 2.0 * (held - hold_from) *
                                                  scale / DT - initial_speed))
                                     if self.feasible_braking and self.mode == "safe" else 0.0)
                    vehicle.position = held
                self._free_idm_cache.pop(id(vehicle), None)
                new_road, new_progress = self._road_state(vehicle)
                vehicle.road = new_road
                self._neighbor_road_state[id(vehicle)] = (new_road, new_progress)
                old_entry = (old_progress, vehicle.creation_id, vehicle)
                new_entry = (new_progress, vehicle.creation_id, vehicle)
                if new_road == old_road and self.mode == "safe":
                    # Lane changes have already updated the complete footprint.
                    # Move the road index once for all occupied sublanes.
                    self._road_index[old_road].move(
                        lane_maps[old_road], self._footprint(vehicle), old_entry, new_entry)
                else:
                    for sub in self._footprint(vehicle):
                        entries = lane_maps[old_road][sub]
                        index = bisect.bisect_left(entries, old_entry)
                        if index < len(entries) and entries[index] == old_entry:
                            entries.pop(index)
                    if new_road != old_road:
                        max_lane = max(0, self._lane_count(new_road, vehicle.kind) - vehicle.occupied)
                        if vehicle.lane > max_lane:
                            vehicle.lane = max_lane
                            new_shift = (vehicle.lane + (vehicle.occupied - 1) / 2.0) * SUBLANE_WIDTH
                            vehicle.start_lateral_shift = vehicle.target_lateral_shift = new_shift
                            vehicle.current_lateral_shift = new_shift
                            vehicle.lane_change_progress = 1.0
                            vehicle.lane_change_from = -1
                            vehicle.dynamic_lateral = False
                    if new_road not in lane_maps:
                        lane_maps[new_road] = self._new_road_lanes(new_road)
                    for sub in self._footprint(vehicle):
                        bisect.insort(lane_maps[new_road][sub], new_entry)
            if (is_in_road and self.mode == "safe" and vehicle.maneuver != "right" and
                    starting_positions[vehicle.creation_id] + vehicle.length / 2 <
                    vehicle.approach_end <= vehicle.position + vehicle.length / 2 and
                    not self._movement_is_green(vehicle.arm, vehicle.maneuver) and
                    not self._movement_is_yellow(vehicle.arm, vehicle.maneuver)):
                self.front_entries_on_red += 1
            if seam_cell is not None:
                seam_index.update(order, vehicle, seam_cell)
            if self.mode == "safe":
                half_length = vehicle.length / 2
                if (vehicle.position - vehicle.connector_end + half_length > 0.0 and
                        starting_positions[vehicle.creation_id] - vehicle.connector_end
                        + half_length <= 0.0):
                    dest_groups[vehicle.to_arm].append(vehicle)
            if vehicle.position >= vehicle.route_end - 0.01:
                self.passed += 1
                # Still in ``self.vehicles`` until the tick ends; the indexed
                # neighbour queries add it back explicitly.
                self._exited_this_tick.append(vehicle)
                for sub in self._footprint(vehicle):
                    entries = lane_maps[new_road][sub]
                    index = bisect.bisect_left(entries, new_entry)
                    if index < len(entries) and entries[index] == new_entry:
                        entries.pop(index)
            else:
                min_lc_speed = 1.5 if vehicle.lane_change_from < 0 else 3.0
                floor = 0.25
                if self.quick_lateral and vehicle.occupied == 1:
                    min_lc_speed = min(min_lc_speed, MOTO_LATERAL_SPEED)
                    floor = MOTO_LATERAL_FLOOR
                elif vehicle.occupied > 1:
                    # A car or a truck steers sideways only while it rolls:
                    # standing, its optional lane change waits (30/11/2026).
                    # Mandatory corridor merges below keep their rate.
                    floor = 0.0
                road_progress = self._road_state(vehicle)[1]
                seam_clearing = (vehicle.lane_change_from < 0 and
                                 not new_road.endswith(("_in", "_out")) and
                                 road_progress < vehicle.length / 2 + 1.5)
                if vehicle.lane_change_progress < 1.0 and not seam_clearing:
                    # Below ``min_lc_speed`` the lateral move continues at a
                    # reduced rate (>= 25 %) instead of freezing: a change
                    # frozen half-way at standstill straddles two corridors
                    # and deadlocks queues (13/11 liveness audit).
                    rate = max(floor, min(1.0, vehicle.speed / min_lc_speed))
                    mandatory_merge = (new_road == vehicle.in_road and
                                       (vehicle.merge_wait > 0.0 or
                                        vehicle.lane != self._route_target_lane(vehicle)))
                    if mandatory_merge:
                        # Mandatory corridor merges keep their full lateral rate.
                        rate = 1.0
                    u = min(1.0, vehicle.lane_change_progress +
                            rate * DT / max(0.001, vehicle.lateral_duration))
                    fallback = False
                    if self.mode == "safe" and LATERAL_FORWARD_TIE:
                        u, fallback = self._lateral_step(
                            vehicle, u, starting_positions[vehicle.creation_id])
                    # Cubic Bezier curve per Naseri et al. (2017) Section 3.1:
                    # y(u) = start + (target - start) * (3u^2 - 2u^3)
                    bezier_u = 3.0 * u * u - 2.0 * u * u * u
                    next_shift = (vehicle.start_lateral_shift +
                        (vehicle.target_lateral_shift - vehicle.start_lateral_shift) * bezier_u)
                    if self.heading_cone and vehicle.gap_path is None:
                        # Sideways no faster than the heading cone allows for
                        # the distance rolled this tick (MOTO_HEADING_SLOPE).
                        # Mandatory corridor merges steer harder (MERGE_SLOPE)
                        # but also only while rolling: a merging truck that
                        # stood at the entry and slid three sublanes swung
                        # its body 37 deg about the rear axle into the next
                        # vehicle to enter (seed 1, x1.3, 01/12/2026). The
                        # hold-point releases above let a merger roll on.
                        rolled = max(0.0, vehicle.position -
                                     starting_positions[vehicle.creation_id])
                        if (self.curve_kinematics_fix and
                                new_road == old_road == vehicle.conn_road):
                            # The cone is an angle to the path: physical metres
                            # rolled, not progress on the reference line (a
                            # scale of 0.8 turned 30 deg into 35).
                            rolled *= scale
                        if vehicle.occupied == 1:
                            allowed = rolled * MOTO_HEADING_SLOPE
                            if (not self.moto_shuffle_standing_only or
                                    max(starting_speeds[vehicle.creation_id], vehicle.speed)
                                    < MOTO_SHUFFLE_MAX_SPEED):
                                # ``moto_shuffle_standing_only``: only a
                                # standing rider walks the bike sideways.
                                allowed += MOTO_SHUFFLE_SPEED * DT
                        elif mandatory_merge and vehicle.wheelbase <= 0.0:
                            allowed = rolled * CAR_MERGE_SLOPE
                        else:
                            allowed = rolled * CAR_HEADING_SLOPE
                        step = next_shift - vehicle.current_lateral_shift
                        if abs(step) > allowed + 1e-12:
                            span = vehicle.target_lateral_shift - vehicle.start_lateral_shift
                            next_shift = vehicle.current_lateral_shift + math.copysign(allowed, step)
                            # Progress matching the reduced offset (the Bezier
                            # profile is monotone in u).
                            share = ((next_shift - vehicle.start_lateral_shift) / span
                                     if abs(span) > 1e-12 else 1.0)
                            share = min(1.0, max(0.0, share))
                            lo_u, hi_u = vehicle.lane_change_progress, u
                            for _ in range(30):
                                mid_u = (lo_u + hi_u) / 2.0
                                if 3.0 * mid_u * mid_u - 2.0 * mid_u * mid_u * mid_u < share:
                                    lo_u = mid_u
                                else:
                                    hi_u = mid_u
                            u = hi_u
                    if vehicle.gap_path is not None and new_road == vehicle.gap_path.road:
                        u = vehicle.gap_path.progress(vehicle.position)
                        next_shift = vehicle.gap_path.shift(vehicle.position)
                    own_lo = min(vehicle.current_lateral_shift, next_shift)
                    own_hi = max(vehicle.current_lateral_shift, next_shift)
                    own_progress = road_progress
                    lateral_blocked = False
                    reach_long = (vehicle.length + self._max_vehicle_length) / 2 + max(
                        1.2, vehicle.gap, self._max_vehicle_gap) + 20.0 * vehicle.lateral_duration
                    nearby = list(self._nearby(new_road, road_progress - reach_long,
                                               road_progress + reach_long))
                    if new_road.endswith("_out"):
                        nearby.extend(other for other in self.vehicles
                                      if other.to_arm == vehicle.to_arm and
                                      other.road == other.conn_road and
                                      abs(other.position - other.connector_end -
                                          road_progress) <= reach_long)
                    near_exit = (new_road == vehicle.conn_road and
                                 vehicle.connector_end - vehicle.position <= reach_long)
                    if near_exit:
                        # Bodies that already crossed the exit seam still
                        # share the space just past the connector end.
                        nearby.extend(other for other in self._nearby(
                            vehicle.out_road, 0.0, reach_long)
                            if other.road == vehicle.out_road)
                    if new_road == vehicle.conn_road and road_progress < reach_long:
                        # A heavy vehicle of the same approach still standing
                        # at the stop line already reaches up to 4.5 m into
                        # the junction with its front.
                        nearby.extend(other for other in self.vehicles
                                      if other.wheelbase > 0.0 and other.arm == vehicle.arm and
                                      other.road == other.in_road and
                                      other.position + other.length / 2 > other.approach_end)
                    for other in nearby:
                        if other is vehicle:
                            continue
                        other_road, other_progress = self._road_state(other)
                        other_shift = other.current_lateral_shift
                        lo, hi = own_lo, own_hi
                        road_progress = own_progress
                        ego_cur, ego_next = vehicle.current_lateral_shift, next_shift
                        if near_exit and other_road == vehicle.out_road:
                            # Compare in exit-road coordinates.
                            seam_progress, cur_out = self._continuous_seam_pose(
                                new_road, other_road, vehicle.current_lateral_shift)
                            _, next_out = self._continuous_seam_pose(
                                new_road, other_road, next_shift)
                            road_progress = (vehicle.position - vehicle.connector_end +
                                             seam_progress)
                            lo, hi = min(cur_out, next_out), max(cur_out, next_out)
                            ego_cur, ego_next = cur_out, next_out
                        elif (other_road == other.in_road and other.wheelbase > 0.0 and
                              new_road == vehicle.conn_road):
                            # Compare in this connector's coordinates.
                            seam_progress, other_shift = self._continuous_seam_pose(
                                other.in_road, new_road, other_shift)
                            other_progress = (other.position - other.approach_end +
                                              seam_progress)
                        elif other_road != new_road:
                            if (not new_road.endswith("_out") or
                                    other_road != other.conn_road or
                                    other.to_arm != vehicle.to_arm):
                                continue
                            seam_progress, other_shift = self._continuous_seam_pose(
                                other.conn_road, new_road, other_shift)
                            other_progress = (other.position - other.connector_end +
                                              seam_progress)
                        separation = abs(other_progress - road_progress) - (
                            vehicle.length + other.length) / 2
                        remaining_change = max(0.0, (1.0 - vehicle.lane_change_progress)
                                               * vehicle.lateral_duration)
                        closing = max(0.0, (other.speed - vehicle.speed)
                                      if other_progress < road_progress else
                                      (vehicle.speed - other.speed))
                        moving_gap = (other.gap + min(8.0, other.speed * other.headway)
                                      if other_progress < road_progress else
                                      vehicle.gap + min(8.0, vehicle.speed * vehicle.headway))
                        needed = max(1.2, vehicle.gap, other.gap, moving_gap)
                        if vehicle.speed < 0.5 and other.speed < 0.5:
                            # Standing bodies that do not overlap lengthwise
                            # cannot meet by a sideways move. The moving-gap
                            # rule (1.2 m) exceeds a car's jam gap (1.0 m), so
                            # a queued follower froze the change half-way.
                            needed = 0.0
                        elif (self.quick_lateral and vehicle.occupied == 1 and
                              other.occupied == 1 and vehicle.speed < 3.0 and
                              other.speed < 3.0):
                            # Two slow motorbikes pass each other sideways
                            # at their jam gap (plus the closing term below)
                            # inside the junction, as riders do; 1.2 m froze
                            # most moves there half-way (29/11/2026). On the
                            # approach and exit roads the road guard keeps
                            # 1.0 m behind a moving body, so the move does
                            # too unless the rider stands with the body ahead.
                            on_road = new_road.endswith(("_in", "_out"))
                            needed = (max(self.standstill_clearance, vehicle.gap, other.gap)
                                      if on_road and not (vehicle.speed < 0.5 and
                                                          other_progress > road_progress)
                                      else max(vehicle.gap, other.gap))
                        if separation - closing * remaining_change >= needed:
                            continue
                        if self._moving_away(ego_cur, ego_next,
                                             other_shift, other_shift):
                            continue
                        lateral_gap = max(lo - other_shift,
                                          other_shift - hi, 0.0)
                        if lateral_gap < (self._half_width(vehicle) +
                                          self._half_width(other) + LATERAL_CLEARANCE):
                            lateral_blocked = True
                            break
                    if (not lateral_blocked and self.side_check_at_line and
                            self._closes_on_neighbour(vehicle, next_shift)):
                        lateral_blocked = True
                    if lateral_blocked and vehicle.gap_path is not None:
                        # The planned path is blocked half-way: hand the move
                        # over to an ordinary lane change from where the body
                        # is (it waits sideways and rolls on with the queue).
                        # Before, the vehicle was put back and stopped every
                        # tick while the path stayed active: a left-turning
                        # car stood 16 m before the line for the whole green
                        # with the left queue behind it (01/12/2026 audit,
                        # seed 2 x0.9, NW).
                        vehicle.gap_path = None
                        vehicle.start_lateral_shift = vehicle.current_lateral_shift
                        vehicle.lane_change_progress = 0.0
                        vehicle.lateral_duration = vehicle.lane_change_duration(
                            abs(vehicle.target_lateral_shift - vehicle.current_lateral_shift))
                        self._axle_cache.clear()
                        self.four_wheel_gap.reject(vehicle, "execution_blocked")
                    if not lateral_blocked:
                        if fallback and u > vehicle.lane_change_progress:
                            self.lateral_fallback_moves += 1
                        vehicle.lane_change_progress = u
                        vehicle.current_lateral_shift = next_shift
                elif vehicle.lane_change_progress >= 1.0:
                    vehicle.current_lateral_shift = vehicle.target_lateral_shift
                survivors.append(vehicle)
        if self.mode == "safe":
            limit = (self.max_decel + 0.5) * DT
            for vehicle in survivors:
                before = starting_speeds.get(vehicle.creation_id)
                if before is not None and before - vehicle.speed > limit:
                    self.hard_brake_events += 1
        self.removed_this_tick.clear()
        self._dest_groups = None
        self.vehicles = survivors
        # The index is only valid inside this tick's movement pass.
        self._road_index = None
        self._exited_this_tick = []
        if self.mode == "safe":
            self._update_body_sweep()
            before_guards = {v.creation_id: v.speed for v in self.vehicles}
            self._resolve_road_conflicts(starting_positions, starting_speeds)
            self._resolve_connector_overlaps(starting_positions, starting_speeds)
            self._resolve_seam_overlaps(starting_positions, starting_speeds)
            self._resolve_body_overlaps(body_start)
        # Recovery nudges and mid-seam corrections operate on continuous
        # shifts. Keep them in the public corridor as well as the lane IDs.
        for vehicle in self.vehicles:
            road = vehicle.road or vehicle.in_road
            props = self.roads[road]
            if not (props.get("brt_sublanes") or props.get("brt_exit")):
                continue
            vehicle.current_lateral_shift = self._regular_shift(
                road, vehicle.occupied, vehicle.current_lateral_shift)
            vehicle.start_lateral_shift = self._regular_shift(
                road, vehicle.occupied, vehicle.start_lateral_shift)
            vehicle.target_lateral_shift = self._regular_shift(
                road, vehicle.occupied, vehicle.target_lateral_shift)
        self._commit_axles()
        if body_start is not None:
            self._final_body_check(body_start)
        if self.mode == "safe":
            limit = (self.max_decel + 0.5) * DT
            for vehicle in self.vehicles:
                vid = vehicle.creation_id
                before = starting_speeds.get(vid)
                if (before is not None and before - vehicle.speed > limit and
                        before_guards.get(vid, 0.0) - vehicle.speed > 1e-9):
                    self.guard_hard_stops += 1
        if self.mode == "safe":
            self._update_standstill()
            if getattr(self, "knot_after", 0.0) > 0 and self._negotiation is not None:
                self._escape_knots()
            if getattr(self, "left_car_inward", False):
                self._move_left_cars_inward()
            if self.exit_spread:
                self._spread_through_exits()

    def _move_left_cars_inward(self):
        """Left-turning cars from an approach with a BRT lane wait at the median side.

        (20/12/2026) On Le Van Luong the cars may not use the BRT lane next to
        the median, so they reach the stop line 3.2 m out from it. The box has
        no BRT lane: past the stop line a left-turning car moves sideways
        towards the inner edge of its connector, a step of at most one
        sublane at a time and only where the move touches no body, over the
        first half of the connector. It then waits for its gap beside the
        left-turning motorbikes instead of across the through streams.
        Heavy vehicles keep their path.
        """
        now = self.cycle * DT
        cooldown = self.__dict__.setdefault("_inward_cooldown", {})
        movers = []
        for v in self.vehicles:
            if (v.maneuver != "left" or v.kind != "car" or v.road != v.conn_road or
                    v.wheelbase > 0.0 or v.lane_change_progress < 1.0 or
                    cooldown.get(v.creation_id, -1.0) > now or
                    not self.roads[v.in_road].get("brt_sublanes")):
                continue
            length = v.connector_end - v.approach_end
            if v.position - v.approach_end > 0.5 * length:
                continue
            n_lanes = self._lane_count(v.conn_road, v.kind)
            target = (n_lanes - 1 - (v.occupied - 1) / 2.0) * SUBLANE_WIDTH
            if v.current_lateral_shift >= target - 0.05:
                continue
            movers.append((v, target, n_lanes))
        if not movers:
            return
        if len(cooldown) > 4 * len(self.vehicles) + 16:
            live = {v.creation_id for v in self.vehicles}
            self.__dict__["_inward_cooldown"] = cooldown = {
                k: t for k, t in cooldown.items() if k in live}
        nearby = []
        for o in self.vehicles:
            if (o.road == o.conn_road or
                    (o.road == o.in_road and o.approach_end - o.position < 15.0) or
                    (o.road == o.out_road and o.position - o.connector_end < 15.0)):
                nearby.append((o, self._body_polygons(o)))
        for v, target, n_lanes in movers:
            base = v.current_lateral_shift
            polys = [(o, poly) for o, poly in nearby if o is not v]
            choice = None
            if self._closing_from_behind(v, target - base, nearby):
                cooldown[v.creation_id] = now + 0.4
                continue
            for size in (SUBLANE_WIDTH, 0.6, 0.4, 0.2):
                step = min(size, target - base)
                if step <= 1e-6:
                    break
                clear = True
                k = max(1, int(math.ceil(step / 0.2 - 1e-9)))
                for j in range(1, k + 1):
                    _, hit = self._free_advance(v, base + step * j / k, polys, 0.0, 0.0)
                    if hit:
                        clear = False
                        break
                if clear:
                    choice = base + step
                    break
            cooldown[v.creation_id] = now + (0.4 if choice is not None else 1.0)
            if choice is None:
                continue
            lane = int(round(choice / SUBLANE_WIDTH - (v.occupied - 1) / 2.0))
            v.lane_change_from = v.lane
            v.lane = max(0, min(n_lanes - v.occupied, lane))
            v.start_lateral_shift = base
            v.target_lateral_shift = choice
            v.lane_change_progress = 0.0
            v.time_since_lane_change = 0.0
            v.lateral_duration = max(0.4, (choice - base) / 0.6)
            self.left_inward_moves += 1

    def _closing_from_behind(self, vehicle, inward, nearby):
        """Whether a faster body behind reaches ``vehicle`` within 2 s in the band
        it would occupy after a sideways move of ``inward`` m to its left."""
        pose = self._route_pose(vehicle, vehicle.position)
        for other, _ in nearby:
            if other is vehicle or other.speed <= vehicle.speed:
                continue
            there = self._route_pose(other, other.position)
            dx, dy = there.x - pose.x, there.y - pose.y
            behind = -(dx * pose.tx + dy * pose.ty)
            left = -dx * pose.ty + dy * pose.tx
            reach = vehicle.half_width + other.half_width + LATERAL_CLEARANCE
            if not (0.0 < behind and -reach < left < min(inward, SUBLANE_WIDTH) + reach):
                continue
            gap = behind - (vehicle.length + other.length) / 2.0
            if gap < 1.0 + 2.0 * (other.speed - vehicle.speed):
                return True
        return False

    def _spread_through_exits(self):
        """Steer through vehicles towards the freest sublane of their exit
        (``exit_spread``). The score of an exit sublane is the smallest time
        separation (s, capped at 6) to a vehicle that will occupy it: the
        difference of arrival times at the exit for a vehicle on another
        connector feeding the same exit, the time to reach the position of
        a vehicle already on the first 40 m of the exit. A sublane further
        from the current one costs 0.25 s per sublane; the vehicle moves
        when the best sublane scores 0.5 s more than its own."""
        now = self.cycle * DT
        cooldown = self.__dict__.setdefault("_spread_cooldown", {})
        movers = []
        for v in self.vehicles:
            if (v.maneuver != "through" or v.arm not in self.exit_spread_arms or
                    v.road != v.conn_road or v.wheelbase > 0.0 or
                    v.lane_change_progress < 1.0 or cooldown.get(v.creation_id, -1.0) > now):
                continue
            length = v.connector_end - v.approach_end
            if v.position - v.approach_end > self.exit_spread_reach * length:
                continue
            movers.append(v)
        if not movers:
            return
        if len(cooldown) > 4 * len(self.vehicles) + 16:
            live = {v.creation_id for v in self.vehicles}
            self.__dict__["_spread_cooldown"] = cooldown = {
                k: t for k, t in cooldown.items() if k in live}
        exits = {v.out_road for v in movers}
        occupancy = {e: [] for e in exits}
        for o in self.vehicles:
            if o.out_road not in occupancy:
                continue
            if o.road == o.conn_road:
                lane = self._mapped_lane(o, o.lane, o.conn_road, o.out_road)
                eta = (o.connector_end - o.position) / max(o.speed, 1.0)
                occupancy[o.out_road].append((lane, lane + o.occupied - 1, eta, 0.0, o))
            elif o.road == o.out_road and o.position - o.connector_end < 40.0:
                lane = int(round(o.current_lateral_shift / SUBLANE_WIDTH - (o.occupied - 1) / 2.0))
                occupancy[o.out_road].append((lane, lane + o.occupied - 1, 0.0,
                                              o.position - o.connector_end, o))
        nearby = None
        for v in movers:
            out_max = self._lane_count(v.out_road, v.kind) - v.occupied
            conn_max = self._lane_count(v.conn_road, v.kind) - v.occupied
            if out_max < 0 or conn_max < 0:
                continue
            here = self._mapped_lane(v, v.lane, v.conn_road, v.out_road)
            v_eta = (v.connector_end - v.position) / max(v.speed, 1.0)
            scores = {}
            for c in range(out_max + 1):
                sep = 6.0
                for lo, hi, eta, ahead, o in occupancy[v.out_road]:
                    if o is v or hi < c or lo > c + v.occupied - 1:
                        continue
                    if ahead > 0.0 or eta == 0.0:
                        s = v_eta + ahead / max(v.speed, 1.0)
                    else:
                        s = abs(eta - v_eta)
                    if s < sep:
                        sep = s
                scores[c] = sep - 0.25 * abs(c - here)
            best = max(scores, key=lambda c: (scores[c], -abs(c - here)))
            if best == here or scores[best] < scores.get(here, -1e9) + 0.5:
                cooldown[v.creation_id] = now + 0.5
                continue
            step_lane = v.lane + (1 if best > here else -1)
            if not 0 <= step_lane <= conn_max:
                cooldown[v.creation_id] = now + 1.0
                continue
            target = (step_lane + (v.occupied - 1) / 2.0) * SUBLANE_WIDTH
            if nearby is None:
                nearby = []
                for o in self.vehicles:
                    if (o.road == o.conn_road or
                            (o.road == o.in_road and o.approach_end - o.position < 15.0) or
                            (o.road == o.out_road and o.position - o.connector_end < 15.0)):
                        nearby.append((o, self._body_polygons(o)))
            base = v.current_lateral_shift
            polys = [(o, poly) for o, poly in nearby if o is not v]
            delta = target - base
            k = max(1, int(math.ceil(abs(delta) / 0.2 - 1e-9)))
            clear = True
            for j in range(1, k + 1):
                _, hit = self._free_advance(v, base + delta * j / k, polys, 0.0, 0.0)
                if hit:
                    clear = False
                    break
            cooldown[v.creation_id] = now + (0.4 if clear else 1.0)
            if not clear:
                continue
            v.lane_change_from = v.lane
            v.lane = step_lane
            v.start_lateral_shift = base
            v.target_lateral_shift = target
            v.lane_change_progress = 0.0
            v.time_since_lane_change = 0.0
            v.lateral_duration = max(0.4, abs(delta) / (0.8 if v.occupied == 1 else 0.5))
            self.exit_spread_moves += 1

    def _update_standstill(self):
        """Standstill clock from the body's real displacement over the tick.

        Measured after every overlap resolver: a vehicle whose reported speed
        stays above zero while the guards put it back each tick (creeping in
        a locked ring, 0.05 m/s for 1624 in seed 42000406) stands still all
        the same. The jam safety net (``jam_timeout``) reads this clock.
        """
        if self._merge_given_up:
            self._merge_given_up &= {v.creation_id for v in self.vehicles
                                     if v.road == v.in_road}
        ref = getattr(self, "_still_ref", {})
        new_ref = {}
        kept = []
        jam = self.jam_timeout > 0 and math.isfinite(self.jam_timeout)
        for vehicle in self.vehicles:
            vid = vehicle.creation_id
            state = (vehicle.road, vehicle.position, vehicle.current_lateral_shift)
            prev = ref.get(vid)
            new_ref[vid] = state
            still = (prev is not None and prev[0] == state[0] and
                     abs(prev[1] - state[1]) <= 0.02 and abs(prev[2] - state[2]) <= 0.02)
            if vehicle.road == vehicle.conn_road and still:
                vehicle.junction_standstill += DT
                if jam and vehicle.junction_standstill > self.jam_timeout:
                    self.jam_removed += 1
                    self.removed_this_tick[vid] = "jam_timeout"
                    new_ref.pop(vid, None)
                    continue
            elif vehicle.road != vehicle.conn_road or not still:
                vehicle.junction_standstill = 0.0
            kept.append(vehicle)
        if len(kept) != len(self.vehicles):
            self.vehicles = kept
        self._still_ref = new_ref

    def _free_advance(self, vehicle, shift, polys, look, clearance, start=0.0):
        """Distance (m, up to ``look``) the body can move along its path at
        lateral ``shift`` before touching a body in ``polys``; the list of
        vehicles it touches first. Positions before ``start`` are not
        tested."""
        saved = (vehicle.position, vehicle.current_lateral_shift, vehicle.road)
        best, hit = 0.0, []
        try:
            for step in (0.0, 0.25, 0.5, 1.0, 1.5, 2.0, 2.5, 3.0, 4.0):
                if step > look:
                    break
                if step < start:
                    continue
                vehicle.position = saved[0] + step
                vehicle.current_lateral_shift = shift
                vehicle.road = saved[2]
                mine = self._body_polygons(vehicle)
                hit = [o for o, ps in polys
                       if any(polygons_overlap(a, b, clearance) for a in mine for b in ps)]
                if hit:
                    break
                best = step
        finally:
            vehicle.position, vehicle.current_lateral_shift, vehicle.road = saved
        return best, hit

    def _body_gap(self, vehicle, other, reach):
        """Distance (m, at most ``reach``) the body of ``vehicle`` can move along
        its path before it comes within 2 cm of the body of ``other`` where that
        one is now."""
        blocker = self._body_polygons(other)
        # ``_road_state`` moves the vehicle to the next road when it looks at a
        # position past the end of this one: the road is put back as well.
        position, road = vehicle.position, vehicle.road
        low, high, x = 0.0, -1.0, 0.0
        try:
            while x < reach:
                x = min(reach, x + 0.25)
                vehicle.position = position + x
                mine = self._body_polygons(vehicle)
                if any(polygons_overlap(a, b, 0.02) for a in mine for b in blocker):
                    high = x
                    break
                low = x
            if high < 0.0:
                return reach
            for _ in range(5):
                middle = 0.5 * (low + high)
                vehicle.position = position + middle
                mine = self._body_polygons(vehicle)
                if any(polygons_overlap(a, b, 0.02) for a in mine for b in blocker):
                    high = middle
                else:
                    low = middle
        finally:
            vehicle.position, vehicle.road = position, road
        return low

    def _heavy_turn_leader(self, vehicle, leader, gap):
        """``(leader, gap, beside)`` of a car or heavy vehicle that turns left from an
        approach with several left-turn lanes.

        The rear axle of a heavy vehicle runs up to 0.8 m inside the path of its front
        axle, into the lane beside it: a car and a truck side by side in such a turn
        pinned each other until the safety net removed the truck (22/12/2026, NW). Of
        two such vehicles, one of them heavy, the one further back follows the other,
        whatever lane it is in; ``beside``: the other one while they still overlap.
        The same holds for a rider on the inner side of a turning heavy vehicle, within
        ``INNER_SWEEP`` m of it (``inner_rider_check``)."""
        beside = None
        for entry in self._box_bodies:
            other = entry[0]
            if (other is vehicle or other.arm != vehicle.arm or other.maneuver != "left" or
                    (vehicle.wheelbase <= 0.0 and other.wheelbase <= 0.0) or
                    other.position - other.length / 2.0 > other.connector_end):
                continue
            if other.occupied == 1 or vehicle.occupied == 1:
                # A rider on the inner side of a turning truck or bus.
                rider, heavy = (vehicle, other) if vehicle.occupied == 1 else (other, vehicle)
                side = rider.current_lateral_shift - heavy.current_lateral_shift
                if (not self.inner_rider_check or rider.road != heavy.road or not
                        0.0 < side < rider.half_width + heavy.half_width + INNER_SWEEP):
                    continue
            elif self.left_corridor_lanes.get(vehicle.arm, 1) <= 1:
                continue
            ahead = other.position - vehicle.position
            if ahead < 0.0 or (ahead == 0.0 and other.creation_id > vehicle.creation_id):
                continue
            bumper = ahead - (vehicle.length + other.length) / 2.0
            if bumper < 0.0:
                if beside is None or other.position < beside.position:
                    beside = other
            elif bumper < gap:
                leader, gap = other, bumper
        return leader, gap, beside

    def _bodies_by_the_box(self):
        """``(vehicle, x, y, tx, ty, half length, half width, speed)`` of the bodies
        in and near the junction, where they are at the start of the step."""
        out = []
        for v in self.vehicles:
            road, progress = self._road_state(v)
            if road == v.in_road:
                if v.approach_end - v.position > 12.0:
                    continue
            elif road == v.out_road and v.position - v.connector_end > 25.0:
                continue
            if v.wheelbase > 0.0:
                pose = self._rigid_pose(v)
            elif v.gap_path is not None and road == v.gap_path.road:
                pose = v.gap_path.pose(self._geometry_roads[road], v.position)
            else:
                pose = self._geometry_roads[road].pose(
                    progress, self._regular_shift(road, v.occupied, v.current_lateral_shift))
            out.append((v, pose.x, pose.y, pose.tx, pose.ty, v.length / 2.0,
                        v.half_width, v.speed))
        return out

    def _path_pose(self, vehicle, ahead):
        """Pose of the body centre ``ahead`` m of progress further along its path,
        at the sideways offset it has now, across the ends of the roads."""
        road, progress = self._road_state(vehicle)
        shift = self._regular_shift(road, vehicle.occupied, vehicle.current_lateral_shift)
        progress += ahead
        if road == vehicle.in_road and progress > vehicle.approach_end:
            along, shift = self._continuous_seam_pose(road, vehicle.conn_road, shift)
            road = vehicle.conn_road
            progress += max(0.0, along) - vehicle.approach_end
        if (road == vehicle.conn_road and
                progress > vehicle.connector_end - vehicle.approach_end):
            along, shift = self._continuous_seam_pose(road, vehicle.out_road, shift)
            road = vehicle.out_road
            progress += max(0.0, along) - (vehicle.connector_end - vehicle.approach_end)
        return self._geometry_roads[road]._pose(progress, shift)

    @staticmethod
    def _boxes_touch(px, py, tx, ty, hl, hw, ox, oy, ux, uy, ol, ow, margin):
        """Two rectangles (centre, direction, half length, half width) come within
        ``margin`` of each other (separating axes)."""
        px: cython.double
        py: cython.double
        tx: cython.double
        ty: cython.double
        hl: cython.double
        hw: cython.double
        ox: cython.double
        oy: cython.double
        ux: cython.double
        uy: cython.double
        ol: cython.double
        ow: cython.double
        margin: cython.double
        dx: cython.double = ox - px
        dy: cython.double = oy - py
        c: cython.double = abs(tx * ux + ty * uy)
        k: cython.double = abs(tx * uy - ty * ux)
        return (abs(dx * tx + dy * ty) <= hl + ol * c + ow * k + margin and
                abs(dx * ty - dy * tx) <= hw + ol * k + ow * c + margin and
                abs(dx * ux + dy * uy) <= ol + hl * c + hw * k + margin and
                abs(dx * uy - dy * ux) <= ow + hl * k + hw * c + margin)

    def _body_in_the_way(self, vehicle, reach, scale):
        """``(acceleration, room, speed)``: the IDM response to the bodies that lie on
        the path of ``vehicle`` within ``reach`` m of progress, the progress left
        before it comes within 2 cm of the first of them, and the speed of that body
        along the path; ``None`` if the path is clear.

        Bodies that stand (slower than ``LOOK_SPEED``) count in any direction, and
        so do bodies at less than twice that speed that the vehicle would reach
        within a second. Slower bodies that still roll count if they head the same
        way, except riders on one connector, who pass each other. A body from the same
        approach that rolls beside or behind this vehicle does not count: the one
        further back gives way (``ROLL_SPEED``). A body that is within the 2 cm
        already is left to the body guard."""
        hl = vehicle.length / 2.0
        hw = vehicle.half_width
        here = self._path_pose(vehicle, 0.0)
        near = []
        for entry in self._box_bodies:
            other = entry[0]
            if other is vehicle:
                continue
            v_o = entry[7]
            if v_o >= self.LOOK_SPEED and (
                    v_o >= vehicle.speed or (
                        vehicle.occupied == 1 and other.occupied == 1 and
                        (other.conn_road == vehicle.conn_road or other.road == vehicle.road))):
                continue
            if (v_o > self.ROLL_SPEED and other.arm == vehicle.arm and
                    (other.position, other.creation_id) < (vehicle.position, vehicle.creation_id) and
                    (other.conn_road == vehicle.conn_road or
                     (other.position < other.connector_end and
                      vehicle.position < vehicle.connector_end))):
                continue
            dx, dy = entry[1] - here.x, entry[2] - here.y
            if dx * dx + dy * dy > (reach + hl + entry[5] + 1.0) ** 2:
                continue
            if dx * here.tx + dy * here.ty < -(hl + entry[5]):
                continue                    # behind (the tail of a car swings out)
            near.append(entry)
        if not near:
            return None
        coarse = [(0.0, here)]
        x = 0.0
        while x < reach:
            x = min(reach, x + 2.0)
            coarse.append((x, self._path_pose(vehicle, x)))
        best = None
        for _, ox, oy, ux, uy, ol, ow, v_o in near:
            x0, q = min(coarse, key=lambda it: (it[1].x - ox) ** 2 + (it[1].y - oy) ** 2)
            dx, dy = ox - q.x, oy - q.y
            c, k = abs(q.tx * ux + q.ty * uy), abs(q.tx * uy - q.ty * ux)
            if abs(dx * q.ty - dy * q.tx) > hw + ol * k + ow * c + 0.2:
                continue
            middle = x0 + (dx * q.tx + dy * q.ty)
            span = hl + ol * c + ow * k + 0.6
            x = max(0.0, middle - span)
            end = min(reach, middle + span)
            if x > end:
                continue
            touch = free = -1.0
            while True:
                q = here if x == 0.0 else self._path_pose(vehicle, x)
                if self._boxes_touch(q.x, q.y, q.tx, q.ty, hl, hw, ox, oy, ux, uy, ol, ow, 0.03):
                    touch = x
                    if free >= 0.0 or x == 0.0:
                        break
                    x = max(0.0, x - 0.25)  # on a tight curve the contact starts earlier
                elif touch >= 0.0:
                    free = x                # going back: the last clear place
                    break
                else:
                    free = x
                    if x >= end:
                        break
                    x = min(end, x + 0.2)
            if touch <= 0.0:
                continue                    # clear, or within the margin already
            if touch > free:
                for _ in range(4):
                    x = 0.5 * (free + touch)
                    q = self._path_pose(vehicle, x)
                    if self._boxes_touch(q.x, q.y, q.tx, q.ty, hl, hw,
                                         ox, oy, ux, uy, ol, ow, 0.03):
                        touch = x
                    else:
                        free = x
            along = 0.0
            if v_o >= self.LOOK_SPEED:
                along = v_o * (q.tx * ux + q.ty * uy)
                if along < 0.5 * v_o:       # crosses the path: a matter of priority
                    if v_o >= 2.0 * self.LOOK_SPEED or free * scale > vehicle.speed:
                        continue
                    along = 0.0
            answer = self._idm(vehicle, free * scale + vehicle.gap, along)
            if best is None or answer < best[0]:
                best = (answer, free, along)
        return best

    def _tight_turn_leader(self, vehicle, progress, leader, gap):
        """Leader and gap on a right-turn or U-turn connector from the bodies
        themselves (``body_gap_turns``)."""
        road = vehicle.conn_road
        for other in self._nearby(road, progress, progress + 9.0):
            if other is vehicle or other.road != road:
                continue
            ahead = self._road_state(other)[1] - progress
            if ahead <= 0.0:
                continue
            bumper = ahead - (vehicle.length + other.length) / 2.0
            if bumper >= min(gap, 3.0):
                continue
            # Corner reach of a car on a 5 m radius: 0.4 m.
            if (abs(other.current_lateral_shift - vehicle.current_lateral_shift) >=
                    vehicle.half_width + other.half_width + 0.45):
                continue
            reach = min(gap, 4.0)
            body = self._body_gap(vehicle, other, reach)
            if body < reach:
                leader, gap = other, body
        return leader, gap

    def _escape_knots(self):
        """Steer sideways around a standing body (knot escape).

        A vehicle on its connector that has stood for ``knot_after`` s with
        the body of another standing vehicle of a different movement in front
        of it (a car: it cannot move 0.5 m along its path; a motorbike: the
        body is within 3 m) looks for the smallest sideways offset, within
        its connector, at which it can both make the move without touching
        anyone and then get past (2 m beyond the point of contact, 2-4 m). It then
        starts that lateral move; the conflict bands follow its real shift,
        so the negotiation re-orders it against its neighbours, and the body
        guard still checks every tick. Motorbikes may offset up to one
        sublane (SUBLANE_WIDTH), cars half a sublane; heavy vehicles hold their
        path. Queued behind a vehicle of the same movement is not a knot.
        """
        now = self.cycle * DT
        cooldown = self._knot_cooldown
        stuck = [v for v in self.vehicles
                 if v.road == v.conn_road and v.junction_standstill >= self.knot_after
                 and v.wheelbase <= 0.0 and v.occupied <= self._occupied["car"]
                 and v.lane_change_progress >= 1.0
                 and cooldown.get(v.creation_id, -1.0) <= now]
        if not stuck:
            return
        if len(cooldown) > 4 * len(self.vehicles) + 16:
            live = {v.creation_id for v in self.vehicles}
            self._knot_cooldown = cooldown = {k: t for k, t in cooldown.items() if k in live}
        centres = {}
        for o in self.vehicles:
            poly = self._body_polygons(o)
            xs = [p[0] for p in poly[0]]
            ys = [p[1] for p in poly[0]]
            centres[o.creation_id] = ((min(xs) + max(xs)) / 2.0, (min(ys) + max(ys)) / 2.0, poly)
        for v in stuck:
            cx, cy, _ = centres[v.creation_id]
            polys = [(o, centres[o.creation_id][2]) for o in self.vehicles
                     if o is not v and
                     abs(centres[o.creation_id][0] - cx) < 14.0 and
                     abs(centres[o.creation_id][1] - cy) < 14.0]
            # Bodies in front: touched (no margin) when moving on along the
            # path, from 0.25 m (a neighbour standing alongside is not touched
            # by a move along the path and does not count). A motorbike also
            # rides around a standing body up to 3 m ahead (a left turner
            # stopped across its sublane); a car only around one it touches.
            look = 3.0 if v.occupied == 1 else 0.5
            ahead, hit = self._free_advance(v, v.current_lateral_shift, polys, look, 0.0, start=0.25)
            if not hit:
                continue  # not held by a body: queue or right-of-way rules
            if any(o.conn_road == v.conn_road or o.speed >= 0.5 for o in hit):
                continue
            need = min(4.0, max(2.0, ahead + 2.0))
            n_lanes = self._lane_count(v.conn_road, v.kind)
            lo_bound = (v.occupied - 1) / 2.0 * SUBLANE_WIDTH
            hi_bound = (n_lanes - 1 - (v.occupied - 1) / 2.0) * SUBLANE_WIDTH
            limit = SUBLANE_WIDTH if v.occupied == 1 else SUBLANE_WIDTH / 2.0
            base = v.current_lateral_shift
            choice = None
            for k in range(1, 7):
                mag = 0.175 * k
                if mag > limit + 1e-9:
                    break
                for sign in (-1.0, 1.0):
                    shift = base + sign * mag
                    if not lo_bound - 1e-6 <= shift <= hi_bound + 1e-6:
                        continue
                    # The sideways move itself, at the current position (bodies
                    # may stay as close as they already are, without contact).
                    clear = True
                    for j in range(1, k + 1):
                        a, h = self._free_advance(v, base + sign * 0.175 * j, polys, 0.0, 0.0)
                        if h:
                            clear = False
                            break
                    if not clear:
                        continue
                    room, _ = self._free_advance(v, shift, polys, need, 0.05)
                    if room >= need:
                        choice = shift
                        break
                if choice is not None:
                    break
            cooldown[v.creation_id] = now + 3.0
            if choice is None:
                continue
            lane = int(round(choice / SUBLANE_WIDTH - (v.occupied - 1) / 2.0))
            lane = max(0, min(n_lanes - v.occupied, lane))
            v.lane_change_from = v.lane
            v.lane = lane
            v.start_lateral_shift = base
            v.target_lateral_shift = choice
            v.lane_change_progress = 0.0
            v.time_since_lane_change = 0.0
            v.lateral_duration = max(0.4, abs(choice - base) / 0.5)
            self.knot_escapes += 1

    def _final_body_check(self, body_start):
        """Last word on body contact, after the axles are committed.

        Bodies are compared exactly (no margin) as the observer and the
        verification compare them. A vehicle in contact with another is put
        back to its whole state at the start of the tick (position, sideways
        state, lane, road, axles) and stops; this repeats until no contact is
        left. Each vehicle is put back at most once, and once every vehicle
        that moved is back the bodies are those of the start of the tick,
        which did not touch. So the loop ends, and no contact survives a tick
        (``body_guard_fallbacks`` counts the vehicles put back; it is 0 when
        the guard above already left every body clear).
        """
        restored = set()
        memo = getattr(self, "_body_memo", None)
        if memo is None:
            memo = {}
        self._body_memo = None
        while True:
            entries = []
            for v in self.vehicles:
                polys, box = self._body_entry(v, memo)
                entries.append((v, polys, box[0], box[1], box[2], box[3]))
            entries.sort(key=lambda e: e[2])
            hit = []
            for i, a in enumerate(entries):
                for b in entries[i + 1:]:
                    if b[2] > a[4]:
                        break
                    if b[3] > a[5] or a[3] > b[5]:
                        continue
                    if any(polygons_overlap(pa, pb, 0.0) for pa in a[1] for pb in b[1]):
                        hit.append((a[0], b[0]))
            if not hit:
                break
            changed = False
            for a, b in hit:
                for v in (a, b):
                    st = body_start.get(v.creation_id)
                    if st is None or v.creation_id in restored:
                        continue
                    (v.position, _, v.lane_change_progress, v.road, v.current_lateral_shift,
                     v.start_lateral_shift, v.target_lateral_shift, v.lane,
                     v.lane_change_from, v.rear_axle, v.front_axle_s, _) = st
                    v.speed = 0.0
                    restored.add(v.creation_id)
                    self.body_guard_fallbacks += 1
                    changed = True
            self._axle_cache.clear()
            if not changed:
                # Only bodies already at their start state are left in
                # contact: they touched before this tick (cannot happen from
                # an empty junction).
                self.body_guard_unresolved += len(hit)
                break
        # A vehicle put back every tick would wait for good: same 20 s limit
        # as for a vehicle the guard keeps stopping.
        timers = {vid: self._fallback_timers.get(vid, 0.0) + DT for vid in restored}
        gone = {v.creation_id for v in self.vehicles
                if timers.get(v.creation_id, 0.0) > self.guard_teleport
                and self._road_state(v)[0] == v.conn_road}
        if gone:
            self.vehicles = [v for v in self.vehicles if v.creation_id not in gone]
            self.removed_this_tick.update(dict.fromkeys(gone, "body_fallback_teleport"))
            self.body_guard_teleports += len(gone)
            self.jam_removed += len(gone)
        self._fallback_timers = {vid: t for vid, t in timers.items() if vid not in gone}

    def _resolve_body_overlaps(self, body_start):
        """Final body guard: no two body footprints overlap after a tick.

        Every move of this tick (along the path and sideways) is a segment
        from the state at the start of the tick to the current state. If two
        bodies overlap, the vehicle whose own move can be shortened to clear
        the other is moved back along its segment (bisection on the fraction
        of the move), as little as needed; if neither can clear alone, both
        go back to their start states, which did not overlap. Moves are only
        ever shortened, so the loop ends, and by induction from an empty
        junction no overlap can appear. A vehicle is never moved back across
        a road boundary it crossed this tick. Interventions are counted in
        ``body_guard_moves``; contacts left (only possible if the start
        states already touched) in ``body_guard_unresolved``.
        """
        if not body_start or not self.vehicles:
            return
        seg = {}
        for v in self.vehicles:
            st = body_start.get(v.creation_id)
            if st is None:
                continue  # spawned this tick, placed clear of others
            p0, v0, u_start, road0, cs0, ss0, ts0, lane0, lcf0 = st[:9]
            road1 = self._road_state(v)[0]
            p1, u1, cs1 = v.position, v.lane_change_progress, v.current_lateral_shift
            end = (v.road, v.current_lateral_shift, v.start_lateral_shift,
                   v.target_lateral_shift, v.lane, v.lane_change_from, u1)
            crossed = road1 != road0
            pmin = p0
            if crossed:
                bound = (v.approach_end if road1 == v.conn_road else v.connector_end) + 1e-6
                pmin = min(max(p0, bound), p1)
            if (abs(p1 - p0) < 1e-9 and abs(cs1 - cs0) < 1e-9 and abs(u1 - u_start) < 1e-12
                    and not crossed):
                continue
            seg[v.creation_id] = [pmin, p1, u_start, u1, not crossed, p0, v0, 1.0,
                                  st, end, crossed, 1.0]

        def place(v, lam, lat=None):
            # ``lam``: share of this tick's move along the path kept;
            # ``lat``: share of its sideways move kept (default the same).
            if lat is None:
                lat = lam
            sg = seg[v.creation_id]
            sg[7], sg[11] = lam, lat
            st, end = sg[8], sg[9]
            if v.wheelbase > 0.0:
                # The axle cache is keyed by position and shift, not by lane
                # and road, which this may change as well.
                self._axle_cache.clear()
            if lam <= 0.0 and (lat <= 0.0 or not sg[4]):
                # Exactly the state at the start of the tick.
                (v.position, _, v.lane_change_progress, v.road, v.current_lateral_shift,
                 v.start_lateral_shift, v.target_lateral_shift, v.lane,
                 v.lane_change_from) = st[:9]
                return
            (v.road, v.current_lateral_shift, v.start_lateral_shift,
             v.target_lateral_shift, v.lane, v.lane_change_from,
             v.lane_change_progress) = end
            v.position = sg[0] + lam * (sg[1] - sg[0])
            if sg[4]:
                v.lane_change_progress = st[2] + lat * (end[6] - st[2]) if st[2] <= end[6] else end[6]
                v.current_lateral_shift = st[4] + lat * (end[1] - st[4])

        cell = 8.0
        body_memo = self._body_memo = {}
        def boxes():
            out = {}
            grid = {}
            for v in self.vehicles:
                polys, box = self._body_entry(v, body_memo)
                out[v.creation_id] = (v, polys, box)
                for gx in range(int(math.floor(box[0] / cell)), int(math.floor(box[2] / cell)) + 1):
                    for gy in range(int(math.floor(box[1] / cell)), int(math.floor(box[3] / cell)) + 1):
                        grid.setdefault((gx, gy), []).append(v.creation_id)
            return out, grid

        # A 1 cm margin on each body: bisection stops right at contact, and
        # the next evaluation of a two-axle body (axles re-integrated after
        # the commit) may differ in the last digits. The 2 cm it leaves
        # between bodies also keeps dense traffic from locking up (1 mm
        # gave more vehicles stuck at 130 % demand).
        margin = 0.01
        # A pair the deadlock breaker found frozen at that margin (every move
        # of either brings them a few mm closer, though never into contact)
        # is checked at 0,1 mm for a while: the exact check after the commit
        # still keeps any contact out (``body_guard_tight``).
        tight = {k: t - DT for k, t in self._tight_pairs.items() if t - DT > 0.0}
        self._tight_pairs = tight
        # Verdicts of pairs whose bodies (the memoised polygon lists, see
        # ``_body_entry``) did not change since they were last compared.
        pair_memo = {}
        def touching(entry, other):
            m = margin
            ia, ib = entry[0].creation_id, other[0].creation_id
            if tight:
                if (ia, ib) in tight or (ib, ia) in tight:
                    m = 0.0001
            if entry[2] is None:
                return any(polygons_overlap(a, b, m) for a in entry[1] for b in other[1])
            key = (ia, ib, m)
            hit = pair_memo.get(key)
            if hit is not None and hit[0] is entry[1] and hit[1] is other[1]:
                return hit[2]
            result = any(polygons_overlap(a, b, m) for a in entry[1] for b in other[1])
            pair_memo[key] = (entry[1], other[1], result)
            return result

        def neighbours(vid, data, grid):
            box = data[vid][2]
            found = set()
            for gx in range(int(math.floor(box[0] / cell)) - 1, int(math.floor(box[2] / cell)) + 2):
                for gy in range(int(math.floor(box[1] / cell)) - 1, int(math.floor(box[3] / cell)) + 2):
                    found.update(grid.get((gx, gy), ()))
            found.discard(vid)
            return [data[o] for o in found]

        def clear_of(v, others):
            own = (v, self._body_polygons(v), None)
            return not any(touching(own, o) for o in others)

        def road_band_ok(v, old_shift):
            # A sideways nudge below must also keep the lateral clearance of
            # the road guard (``_resolve_road_conflicts``) to every vehicle
            # beside v on its road, unless the pair already shared a band.
            # Bodies 0,02-0,1 m apart are clear here but in one band there,
            # and the guard then pushed the one behind back by up to a body
            # length (seed 4: a car 2,85 m back after a standing motorbike
            # beside it edged 0,3 m towards it, 29/11/2026).
            road_v, prog_v = self._road_state(v)
            if not road_v.endswith(("_in", "_out")):
                return True
            for o in self.vehicles:
                if o is v:
                    continue
                road_o, prog_o = self._road_state(o)
                if road_o != road_v:
                    continue
                need = v.half_width + o.half_width + LATERAL_CLEARANCE
                if (abs(v.current_lateral_shift - o.current_lateral_shift) >= need or
                        abs(old_shift - o.current_lateral_shift) < need):
                    continue
                rear = v if prog_v < prog_o else o
                clearance = 0.0 if rear.speed < 0.5 else max(self.standstill_clearance, v.gap, o.gap)
                if abs(prog_v - prog_o) < (v.length + o.length) / 2 + clearance:
                    return False
            return True

        def shorten_from(v, others, hi):
            lo = 0.0
            place(v, hi)
            if clear_of(v, others):
                return hi
            for _ in range(18):
                mid = (lo + hi) / 2.0
                place(v, mid)
                if clear_of(v, others):
                    lo = mid
                else:
                    hi = mid
            return lo

        def shorten(v, others):
            """Largest part (<= current) of v's move clear of ``others``, as
            (share along the path, share sideways); None if even the start
            of the move touches one of them. A sideways move that runs into a
            neighbour is given up first: a vehicle that can still go straight
            on is not stopped for it."""
            sg = seg[v.creation_id]
            f0, l0 = sg[7], sg[11]
            if sg[4] and l0 > 0.0:
                place(v, f0, 0.0)
                if clear_of(v, others):
                    lo, hi = 0.0, l0
                    for _ in range(18):
                        mid = (lo + hi) / 2.0
                        place(v, f0, mid)
                        if clear_of(v, others):
                            lo = mid
                        else:
                            hi = mid
                    place(v, f0, lo)
                    return (f0, lo)
            place(v, 0.0, 0.0)
            if not clear_of(v, others):
                place(v, f0, l0)
                return None
            lo, hi = 0.0, 1.0
            for _ in range(18):
                mid = (lo + hi) / 2.0
                place(v, mid * f0, mid * l0)
                if clear_of(v, others):
                    lo = mid
                else:
                    hi = mid
            place(v, lo * f0, lo * l0)
            return (lo * f0, lo * l0)

        moved = set()
        stuck = set()
        aborted = set()
        blocked_by = {}
        for _ in range(4 * len(self.vehicles) + 8):
            data, grid = boxes()
            pair = None
            for vid, entry in data.items():
                box = entry[2]
                for other in neighbours(vid, data, grid):
                    if other[0].creation_id < vid or (vid, other[0].creation_id) in stuck:
                        continue
                    # Bounding boxes 5 cm apart cannot touch at the 1 cm
                    # margin: the same verdict as ``touching``, without it.
                    ob = other[2]
                    if (box[2] + 0.05 < ob[0] or ob[2] + 0.05 < box[0] or
                            box[3] + 0.05 < ob[1] or ob[3] + 0.05 < box[1]):
                        continue
                    if touching(entry, other):
                        pair = (entry[0], other[0])
                        break
                if pair:
                    break
            if pair is None:
                break
            a, b = pair
            options = []
            for x, y in ((a, b), (b, a)):
                if x.creation_id not in seg or (seg[x.creation_id][7] <= 0.0 and
                                                seg[x.creation_id][11] <= 0.0):
                    continue
                sg = seg[x.creation_id]
                keep = (sg[7], sg[11])
                others = neighbours(x.creation_id, data, grid)
                lam = shorten(x, others)
                place(x, *keep)
                if lam is not None:
                    side = abs(sg[9][1] - sg[8][4]) if sg[4] else 0.0
                    cost = (keep[0] - lam[0]) * abs(sg[1] - sg[0]) + (keep[1] - lam[1]) * side
                    options.append((cost, x.creation_id, x, lam))
            if options:
                options.sort(key=lambda o: (o[0], o[1]))
                _, _, x, lam = options[0]
                place(x, *lam)
                moved.add(x.creation_id)
                blocked_by[x.creation_id] = b if x is a else a
                continue
            backed = False
            for x in (a, b):
                if x.creation_id in seg and (seg[x.creation_id][7] > 0.0 or
                                             seg[x.creation_id][11] > 0.0):
                    place(x, 0.0, 0.0)
                    moved.add(x.creation_id)
                    backed = True
            if backed:
                # Neither move alone clears the other's: both went back. Give
                # the one further downstream as much of its move as it can
                # take with the other standing at its start, so that a pair
                # pressing into one gap cannot freeze each other for good.
                def rank(x):
                    r = self._road_state(x)[0]
                    return (2 if r == x.out_road else 1 if r == x.conn_road else 0, x.position)
                first = max((a, b), key=rank)
                second = a if first is b else b
                if first.creation_id in seg:
                    sg = seg[first.creation_id]
                    sg[7] = 1.0
                    place(first, 0.0)
                    data2, grid2 = boxes()
                    lam = shorten_from(first, neighbours(first.creation_id, data2, grid2), 1.0)
                    place(first, lam)
                    blocked_by[first.creation_id] = second
                if second.creation_id in seg and seg[second.creation_id][7] <= 0.25:
                    blocked_by.setdefault(second.creation_id, first)
                continue
            if not backed:
                # Within the margin of each other at the start of the tick:
                # nothing to undo here (the exact check below decides).
                self.body_guard_near_start += 1
                stuck.add((min(a.creation_id, b.creation_id), max(a.creation_id, b.creation_id)))
        # Deadlock breaker. On the stop-line jog a body that is tangent to its
        # path turns as its centre passes the kink, and its rear corner can
        # swing into a vehicle standing just beside it; in a full junction a
        # few bodies can also press into one gap. The guard would then stop
        # the same vehicle every tick for good. After 1 s of that the blocked
        # vehicle steers a little sideways (up to 0,8 m, as a driver pulling
        # out past a neighbour would), if that clears every body
        # (``body_guard_nudges``). A vehicle still held by the guard after
        # ``guard_teleport`` seconds is taken out of the junction like the
        # jam safety net (``body_guard_teleports``, also in ``jam_removed``).
        by_id = {v.creation_id: v for v in self.vehicles}
        waits = self._body_guard_waits
        live = {}
        for vid, other in blocked_by.items():
            sg = seg.get(vid)
            x = by_id.get(vid)
            if sg is None or x is None or sg[7] > 0.25:
                continue
            live[vid] = waits.get(vid, 0) + 1
            if live[vid] < 5:
                continue
            road_x = self._road_state(x)[0]
            lo_lim, hi_lim = -math.inf, math.inf
            if road_x == x.in_road or road_x == x.out_road:
                lanes = self._lane_count(road_x, x.kind)
                lo_lim = (x.occupied - 1) / 2.0 * SUBLANE_WIDTH
                hi_lim = (lanes - 1 - (x.occupied - 1) / 2.0) * SUBLANE_WIDTH
            lam_prev, lateral_prev = (sg[7], sg[11]), sg[4]
            place(x, 1.0)
            sg[4] = False
            base_shift = x.current_lateral_shift
            data, grid = boxes()
            others = neighbours(vid, data, grid)
            done = False
            for d in (0.15, 0.3, 0.45, 0.6, 0.8):
                for sign in (1.0, -1.0):
                    shift = base_shift + sign * d
                    if not lo_lim - 1e-9 <= shift <= hi_lim + 1e-9:
                        continue
                    x.current_lateral_shift = shift
                    if clear_of(x, others) and road_band_ok(x, base_shift):
                        done = True
                        break
                if done:
                    break
            if not done:
                x.current_lateral_shift = base_shift
                # The blocked body has no room to steer, but the one holding
                # it is a narrower vehicle standing beside it (typically a
                # motorbike squeezed along the flank of a truck whose body
                # turns into the connector). That rider edges a little
                # sideways, as one would to let the truck through, if that
                # clears every body (``body_guard_yields``).
                y = other if other is not None else None
                if (y is not None and y.creation_id in by_id and y.speed < 0.5
                        and self._half_width(y) < self._half_width(x)):
                    road_y = self._road_state(y)[0]
                    ylo, yhi = -math.inf, math.inf
                    if road_y == y.in_road or road_y == y.out_road:
                        lanes_y = self._lane_count(road_y, y.kind)
                        ylo = (y.occupied - 1) / 2.0 * SUBLANE_WIDTH
                        yhi = (lanes_y - 1 - (y.occupied - 1) / 2.0) * SUBLANE_WIDTH
                    y_shift = y.current_lateral_shift
                    for d in (0.05, 0.1, 0.2, 0.3, 0.45):
                        for sign in (1.0, -1.0):
                            shift = y_shift + sign * d
                            if not ylo - 1e-9 <= shift <= yhi + 1e-9:
                                continue
                            y.current_lateral_shift = shift
                            if y.wheelbase > 0.0:
                                self._axle_cache.clear()
                            data_y, grid_y = boxes()
                            if (clear_of(y, neighbours(y.creation_id, data_y, grid_y)) and
                                    clear_of(x, neighbours(vid, data_y, grid_y)) and
                                    road_band_ok(y, y_shift)):
                                done = True
                                break
                        if done:
                            break
                    if done:
                        y.start_lateral_shift = y.target_lateral_shift = y.current_lateral_shift
                        y.lane_change_progress = 1.0
                        sg_y = seg.get(y.creation_id)
                        if sg_y is not None:
                            sg_y[9] = (y.road, y.current_lateral_shift, y.start_lateral_shift,
                                       y.target_lateral_shift, y.lane, y.lane_change_from, 1.0)
                        self.body_guard_yields += 1
                    else:
                        y.current_lateral_shift = y_shift
                        if y.wheelbase > 0.0:
                            self._axle_cache.clear()
            if not done and live[vid] >= 15:
                # Still held after 3 s: stronger means.
                x.current_lateral_shift = base_shift
                if x.wheelbase > 0.0:
                    self._axle_cache.clear()
                data, grid = boxes()
                others = neighbours(vid, data, grid)
                own = (x, self._body_polygons(x), None)
                hold = [o[0] for o in others if touching(own, o)]
                # (1) Frozen only by the 1 cm margin: check the pair at 0,1 mm.
                for o in hold:
                    tight[(vid, o.creation_id)] = 8.0
                if clear_of(x, others):
                    done = True
                    self.body_guard_tight += 1
                # (2) Steer of the held vehicle itself under tight clearance.
                if not done:
                    for d in (0.05, 0.1, 0.15, 0.2, 0.3, 0.45, 0.6, 0.8):
                        for sign in (1.0, -1.0):
                            shift = base_shift + sign * d
                            if not lo_lim - 1e-9 <= shift <= hi_lim + 1e-9:
                                continue
                            x.current_lateral_shift = shift
                            if x.wheelbase > 0.0:
                                self._axle_cache.clear()
                            if clear_of(x, others) and road_band_ok(x, base_shift):
                                done = True
                                break
                        if done:
                            break
                    if not done:
                        x.current_lateral_shift = base_shift
                        if x.wheelbase > 0.0:
                            self._axle_cache.clear()
                # (3) Every standing vehicle in the way edges sideways, either
                # with x at its lane or shifted sideways too (corner lock).
                if not done:
                    x_candidates = [(0.0, 0.0)] + [
                        (d, sign)
                        for d in (0.05, 0.1, 0.2, 0.3, 0.45, 0.6, 0.8)
                        for sign in (1.0, -1.0)
                    ]
                    for dx, sx in x_candidates:
                        shift_x = base_shift + sx * dx
                        if not lo_lim - 1e-9 <= shift_x <= hi_lim + 1e-9:
                            continue
                        x.current_lateral_shift = shift_x
                        if x.wheelbase > 0.0:
                            self._axle_cache.clear()
                        own_x = (x, self._body_polygons(x), None)
                        hold_x = hold if dx == 0.0 else [o[0] for o in others if touching(own_x, o)]
                        if not hold_x or len(hold_x) > 3 or not all(y.speed < 0.5 for y in hold_x):
                            continue
                        saved = [(y, y.current_lateral_shift) for y in hold_x]
                        ok = True
                        for y in hold_x:
                            road_y = self._road_state(y)[0]
                            ylo, yhi = -math.inf, math.inf
                            if road_y == y.in_road or road_y == y.out_road:
                                lanes_y = self._lane_count(road_y, y.kind)
                                ylo = (y.occupied - 1) / 2.0 * SUBLANE_WIDTH
                                yhi = (lanes_y - 1 - (y.occupied - 1) / 2.0) * SUBLANE_WIDTH
                            y_shift = y.current_lateral_shift
                            stepped = False
                            for d in (0.05, 0.1, 0.2, 0.3, 0.45, 0.6, 0.8):
                                for sign in (1.0, -1.0):
                                    shift = y_shift + sign * d
                                    if not ylo - 1e-9 <= shift <= yhi + 1e-9:
                                        continue
                                    y.current_lateral_shift = shift
                                    if y.wheelbase > 0.0:
                                        self._axle_cache.clear()
                                    data_y, grid_y = boxes()
                                    if (clear_of(y, neighbours(y.creation_id, data_y, grid_y)) and
                                            road_band_ok(y, y_shift)):
                                        stepped = True
                                        break
                                if stepped:
                                    break
                            if not stepped:
                                y.current_lateral_shift = y_shift
                                if y.wheelbase > 0.0:
                                    self._axle_cache.clear()
                                ok = False
                                break
                        if ok:
                            data_y, grid_y = boxes()
                            ok = (clear_of(x, neighbours(vid, data_y, grid_y)) and
                                  (dx == 0.0 or road_band_ok(x, base_shift)))
                        if ok:
                            for y, _ in saved:
                                y.start_lateral_shift = y.target_lateral_shift = y.current_lateral_shift
                                y.lane_change_progress = 1.0
                                sg_y = seg.get(y.creation_id)
                                if sg_y is not None:
                                    sg_y[9] = (y.road, y.current_lateral_shift, y.start_lateral_shift,
                                               y.target_lateral_shift, y.lane, y.lane_change_from, 1.0)
                                self.body_guard_yields += 1
                            done = True
                            break
                        for y, sh in saved:
                            y.current_lateral_shift = sh
                        self._axle_cache.clear()
                    if not done:
                        x.current_lateral_shift = base_shift
                        if x.wheelbase > 0.0:
                            self._axle_cache.clear()
            if done:
                x.start_lateral_shift = x.target_lateral_shift = x.current_lateral_shift
                x.lane_change_progress = 1.0
                sg[9] = (x.road, x.current_lateral_shift, x.start_lateral_shift,
                         x.target_lateral_shift, x.lane, x.lane_change_from, 1.0)
                self.body_guard_nudges += 1
                live.pop(vid, None)
            else:
                sg[4] = lateral_prev
                place(x, *lam_prev)
        self._body_guard_waits = live
        self._body_guard_blockers = {
            vid: blocked_by[vid].creation_id
            for vid in live
            if blocked_by.get(vid) is not None
        }
        timers = self._body_guard_timers
        new_timers = {}
        teleport = []
        for vid in blocked_by:
            x = by_id.get(vid)
            sg = seg.get(vid)
            if x is None or sg is None or sg[7] > 0.25:
                continue
            new_timers[vid] = timers.get(vid, 0.0) + DT
            if new_timers[vid] > self.guard_teleport and self._road_state(x)[0] == x.conn_road:
                teleport.append(x)
        self._body_guard_timers = new_timers
        if teleport:
            gone = {x.creation_id for x in teleport}
            self.vehicles = [v for v in self.vehicles if v.creation_id not in gone]
            self.removed_this_tick.update(dict.fromkeys(gone, "body_guard_teleport"))
            self.body_guard_teleports += len(gone)
            self.jam_removed += len(gone)
            moved -= gone
        for vid in moved:
            sg = seg[vid]
            v = next(x for x in self.vehicles if x.creation_id == vid)
            v.speed = max(0.0, min(v.speed, 2.0 * (v.position - sg[5]) / DT - sg[6]))
        self.body_guard_moves += len(moved)
        if moved:
            self._axle_cache.clear()

    @cython.annotation_typing(True)
    def _resolve_connector_overlaps(self, starting_positions, starting_speeds):
        """Stop a following connector body before it enters an occupied footprint.

        The negotiation model works with sampled centerline bands. Curved,
        offset connector lanes can still bring two rectangles together.
        This final geometry check only retreats within the distance travelled
        in the current tick and never rewinds to an earlier tick.
        """
        vehicle: Vehicle
        groups = {}
        # The 8 m window below covers two passenger cars; longer bodies
        # overlap at larger centre distances.
        slack = self._length_slack()
        for vehicle in self.vehicles:
            road, progress = self._road_state(vehicle)
            if not road.endswith(("_in", "_out")):
                groups.setdefault(road, []).append((progress, vehicle))
        for road, entries in groups.items():
            entries.sort(key=lambda item: item[0], reverse=True)
            placed = []
            def make_polygons(item):
                # Physical bodies: the corner reach (``body_sweep``) already
                # widens the lateral rules that keep vehicles apart.
                return self._body_polygons(item, road)

            def touches(item, blockers):
                own = make_polygons(item)
                return any(polygons_overlap(a, b, 0.0)
                           for polygons in blockers for a in own for b in polygons)
            for progress, vehicle in entries:
                blockers = [other for ahead, _, other in placed
                            if ahead - progress < 8.0 + slack]
                if blockers and touches(vehicle, blockers):
                    end = vehicle.position
                    start = min(end, starting_positions.get(vehicle.creation_id, end))
                    vehicle.position = start
                    if not touches(vehicle, blockers):
                        lo, hi = start, end
                        for _ in range(18):
                            mid = (lo + hi) / 2
                            vehicle.position = mid
                            if touches(vehicle, blockers):
                                hi = mid
                            else:
                                lo = mid
                        vehicle.position = lo
                    distance = vehicle.position - start
                    vehicle.speed = max(0.0, min(vehicle.speed,
                        2.0 * distance / DT - starting_speeds.get(vehicle.creation_id, 0.0)))
                placed.append((vehicle.position - vehicle.approach_end,
                               vehicle, make_polygons(vehicle)))

    @cython.annotation_typing(True)
    def _resolve_seam_overlaps(self, starting_positions, starting_speeds):
        """Stop an approach body short of a body just past the stop line,
        when one of the two is a heavy vehicle.

        ``_resolve_connector_overlaps`` compares bodies on the same connector
        only. At the stop-line seams the connector starts with a jog of up to
        ~10 degrees, so a vehicle still on the approach and the rear unit of
        a truck or bus already on the connector are turned against each
        other: a route gap of more than a metre can still let the corner of
        the follower into the truck. Like the connector guard this only
        shortens the follower's move of this tick; it never moves anybody
        back beyond its start. Pairs of light vehicles keep the original
        behaviour.
        """
        vehicle: Vehicle
        other: Vehicle
        if not any(v.wheelbase > 0.0 for v in self.vehicles):
            return
        near_seam = {}
        for other in self.vehicles:
            if (other.road == other.conn_road and
                    other.position - other.approach_end < max(other.length, 9.0) + 2.0):
                near_seam.setdefault(other.arm, []).append(other)
        for vehicle in self.vehicles:
            if (vehicle.road != vehicle.in_road or
                    vehicle.approach_end - vehicle.position > vehicle.length / 2 + 2.0):
                continue
            # Pairs with a heavy vehicle on either side; light pairs keep the
            # original behaviour.
            blockers = [other for other in near_seam.get(vehicle.arm, ())
                        if other.wheelbase > 0.0 or vehicle.wheelbase > 0.0]
            if not blockers:
                continue
            end = vehicle.position
            start = min(end, starting_positions.get(vehicle.creation_id, end))
            if end - start < 1e-9:
                continue
            bodies = [polygon for other in blockers if other.position > vehicle.position
                      for polygon in self._body_polygons(other)]

            def touches():
                return any(polygons_overlap(own, other, 0.0)
                           for own in self._body_polygons(vehicle, vehicle.in_road)
                           for other in bodies)
            if not bodies or not touches():
                continue
            vehicle.position = start
            if touches():
                vehicle.position = end  # contact from an earlier tick: leave it
                continue
            lo, hi = start, end
            for _ in range(18):
                vehicle.position = (lo + hi) / 2
                if touches():
                    hi = vehicle.position
                else:
                    lo = vehicle.position
            vehicle.position = lo
            vehicle.speed = max(0.0, min(vehicle.speed, 2.0 * (lo - start) / DT -
                                         starting_speeds.get(vehicle.creation_id, 0.0)))

    def _lateral_step(self, vehicle, u, start_position):
        """Lateral progress of this tick in safe mode (29/11/2026).

        ``u`` is the progress the timed Bezier move would reach. The sideways
        step |y(u) - y(u0)| is capped at the forward distance moved this tick
        times tan(delta_max) (``LATERAL_TAN_*``), solved for u by bisection
        (y is monotone on [0, 1]): a vehicle that does not move forward
        pauses its lateral move. After LATERAL_FALLBACK_AFTER s at standstill
        it continues at the former 25 % rate instead (the caller still checks
        that the target band is free). Returns ``(u, fallback_used)``.
        """
        u0 = vehicle.lane_change_progress
        advance = max(0.0, vehicle.position - start_position)
        cid = vehicle.creation_id
        if advance < 0.01:
            stall = self._lateral_stall.get(cid, 0.0) + DT
            self._lateral_stall[cid] = stall
        else:
            stall = 0.0
            self._lateral_stall.pop(cid, None)
        delta = abs(vehicle.target_lateral_shift - vehicle.start_lateral_shift)
        b0 = 3.0 * u0 * u0 - 2.0 * u0 * u0 * u0
        b1 = 3.0 * u * u - 2.0 * u * u * u
        room = advance * (LATERAL_TAN_MOTO if vehicle.occupied == 1 else LATERAL_TAN_CAR)
        capped = u
        if delta * (b1 - b0) > room + 1e-12:
            goal = b0 + room / delta
            lo, hi = u0, u
            for _ in range(40):
                mid = 0.5 * (lo + hi)
                if 3.0 * mid * mid - 2.0 * mid * mid * mid <= goal:
                    lo = mid
                else:
                    hi = mid
            capped = lo
        if stall >= LATERAL_FALLBACK_AFTER - 1e-9:
            slow = min(1.0, u0 + 0.25 * DT / max(0.001, vehicle.lateral_duration))
            if slow > capped:
                return slow, True
        if capped >= 1.0:
            self._lateral_stall.pop(cid, None)
        return capped, False

    @cython.annotation_typing(True)
    def _resolve_road_conflicts(self, starting_positions=None, starting_speeds=None):
        """Keep vehicle bodies and their minimum clearance apart on road links.

        Connector links form the intersection and are intentionally excluded.
        Progress is road-relative: vehicles entering the same exit from different
        arms have different cumulative route positions.
        """
        progress: cython.double
        allowed: cython.double
        ahead_progress: cython.double
        correction: cython.double
        clearance: cython.double
        slack: cython.double
        v0: cython.double
        shortest: cython.double
        contact: cython.double
        vehicle: Vehicle
        ahead: Vehicle
        feasible = (self.feasible_braking and starting_positions is not None and
                    starting_speeds is not None)
        by_road = {}
        # The 6 m window below is a car length plus its clearance.
        slack = self._length_slack()
        for vehicle in self.vehicles:
            road, progress = self._road_state(vehicle)
            if road.endswith(("_in", "_out")):
                by_road.setdefault(road, []).append((progress, vehicle))
        for road, entries in by_road.items():
            entries.sort(key=lambda item: item[0], reverse=True)
            settled = []
            for progress, vehicle in entries:
                allowed = progress
                # Progress decreases through this road. Once a settled body is
                # outside the forward window, it cannot constrain a later entry.
                settled = [pair for pair in settled if pair[0] - progress <= 6.0 + slack]
                for ahead_progress, ahead in reversed(settled):
                    # Physical body widths: this guard moves vehicles back,
                    # it must not act on the corner reach (``body_sweep``)
                    # that only keeps traffic clear of long bodies.
                    if abs(vehicle.current_lateral_shift - ahead.current_lateral_shift) >= (
                            vehicle.half_width + ahead.half_width +
                            (0.0 if feasible or (self.quick_lateral and vehicle.speed < 0.5 and
                                     vehicle.lane_change_progress >= 1.0 and
                                     ahead.lane_change_progress >= 1.0)
                             else LATERAL_CLEARANCE)):
                        # A standing body beside another one (no lateral
                        # overlap, neither changing lanes) is left alone:
                        # pushing it back for the 10 cm clearance alone
                        # fought the body resolver tick after tick (seed 8,
                        # 2,600 veh/h, t = 475 s). Behind a body that is
                        # still moving sideways the clearance stays: without
                        # it a truck stood 5 cm into the rear of a merging
                        # car, which then could never finish its merge
                        # (seed 5, t = 150 s, permanent).
                        continue
                    clearance = max(self.standstill_clearance, vehicle.gap, ahead.gap)
                    if vehicle.speed < 0.5:
                        # A standing merger may slot in just ahead of a
                        # standing follower (see ``_choose_lane``). Bodies
                        # that do not overlap are left where they are: a
                        # standing follower is never pushed backwards to
                        # restore the moving clearance (also not when its
                        # leader pulls away), it simply waits for the gap.
                        clearance = 0.0
                    elif ahead.speed >= vehicle.speed and ahead_progress - progress >= (
                            vehicle.length + ahead.length) / 2:
                        # Opening gap: ``_move`` never lets the follower close
                        # in on it; restoring the clearance by pushing the
                        # follower back would only move it backwards. Bodies
                        # that overlap still get the full clearance.
                        clearance = min(clearance, ahead_progress - progress -
                                        (vehicle.length + ahead.length) / 2)
                    limit = ahead_progress - (vehicle.length + ahead.length) / 2 - clearance
                    if starting_positions is not None:
                        # The clearance is restored by taking back this
                        # tick's move only, never by moving the vehicle
                        # behind where it started the tick (a leader that
                        # braked after the follower moved, 30/11/2026).
                        # Bodies alongside each other as well: a rider that
                        # walked its bike to 5 cm beside a car, which had
                        # been put back from the junction after the rider's
                        # sideways check, was thrown 2.6 m backwards
                        # (01/12/2026 audit). Contact itself is left to the
                        # body guards, which also take back sideways moves.
                        start = starting_positions.get(vehicle.creation_id)
                        if start is not None:
                            if feasible:
                                # The clearance is a comfort distance: it is
                                # restored with at most the emergency
                                # deceleration. Only contact stops harder.
                                v0 = starting_speeds.get(vehicle.creation_id, 0.0)
                                shortest = (v0 * DT - 0.5 * self.max_decel * DT * DT
                                            if v0 >= self.max_decel * DT else
                                            0.5 * v0 * v0 / self.max_decel)
                                contact = limit + clearance
                                limit = min(contact, max(
                                    limit, progress - (vehicle.position - start) + shortest))
                            limit = max(limit, min(progress, progress - (vehicle.position - start)))
                    allowed = min(allowed, limit)
                    if allowed < progress and not feasible:
                        vehicle.speed = min(vehicle.speed, ahead.speed)
                if allowed < progress:
                    correction = progress - allowed
                    vehicle.position -= correction
                    if feasible:
                        start = starting_positions.get(vehicle.creation_id)
                        if start is None:
                            vehicle.speed = min(vehicle.speed, ahead.speed)
                        else:
                            vehicle.speed = max(0.0, min(
                                vehicle.speed, 2.0 * (vehicle.position - start) / DT -
                                starting_speeds.get(vehicle.creation_id, 0.0)))
                    # Hold a vehicle at the end of its connector when the exit
                    # lacks room. Keep the road state consistent with its
                    # position so the next step can wait for the exit to clear.
                    if road.endswith("_out") and allowed < 0.0:
                        connector = vehicle.conn_road
                        shift = self._inverse_seam_shift(
                            connector, road, vehicle.current_lateral_shift)
                        half = (vehicle.occupied - 1) / 2.0
                        last_lane = self._lane_count(connector, vehicle.kind) - vehicle.occupied
                        shift = min(max(shift, half * SUBLANE_WIDTH),
                                    (last_lane + half) * SUBLANE_WIDTH)
                        vehicle.lane = int(round(shift / SUBLANE_WIDTH - half))
                        vehicle.road = connector
                        vehicle.current_lateral_shift = shift
                        vehicle.start_lateral_shift = shift
                        vehicle.target_lateral_shift = shift
                        vehicle.lane_change_progress = 1.0
                        vehicle.lane_change_from = -1
                        vehicle.dynamic_lateral = False
                    # Rounding residues (~1e-15 m) are not corrections.
                    if correction > 1e-9:
                        self.road_safety_corrections += 1
                    if correction > self.max_road_safety_correction:
                        self.largest_road_safety_event = (
                            self.cycle, road, vehicle.demand_row_id, correction)
                    self.max_road_safety_correction = max(
                        self.max_road_safety_correction, correction)
                if vehicle.road == road:
                    settled.append((allowed, vehicle))

    @cython.annotation_typing(True)
    def _choose_lane(self, vehicle: Vehicle, lane_maps):
        progress: cython.double
        stop_gap: cython.double
        old_gap: cython.double
        front_gap: cython.double
        back_gap: cython.double
        old_acc: cython.double
        gain: cython.double
        best_gain: cython.double
        min_gain: cython.double
        target_acc: cython.double
        follower_delta: cython.double
        leader_speed: cython.double
        urgency: cython.double
        cand_shift: cython.double
        lo_lat: cython.double
        hi_lat: cython.double
        long_sep: cython.double
        closing: cython.double
        jam: cython.double
        lat_gap: cython.double
        other: Vehicle
        if self.mode == "gama_2025_6_4":
            return self._choose_lane_gama(vehicle, lane_maps)
        road, progress = self._neighbor_road_state[id(vehicle)]
        if vehicle.gap_path is not None and vehicle.lane_change_progress >= 1.0:
            vehicle.gap_path = None
            self.four_wheel_gap.counts[(vehicle.kind, "completed")] += 1
        elif (vehicle.gap_path is not None and vehicle.speed < 0.1 and
                vehicle.lane_change_from >= 0 and road == vehicle.in_road and
                vehicle.time_since_lane_change >= GAP_PATH_ABORT_AFTER):
            # A car standing early in its gap path (the body still mostly in
            # its own band) because a body now holds the target band: when
            # its own band offers more room, it steers back there. Its lateral
            # move only progresses as it rolls, and it stood behind the target
            # band's body for good (01/12/2026 audit).
            origin_lane = vehicle.lane_change_from
            origin = (origin_lane + (vehicle.occupied - 1) / 2.0) * SUBLANE_WIDTH
            target = vehicle.target_lateral_shift
            cur = vehicle.current_lateral_shift
            if abs(cur - origin) < abs(cur - target):
                target_gap = self._neighbors(vehicle, vehicle.lane, lane_maps)[1]
                origin_gap = self._neighbors(vehicle, origin_lane, lane_maps)[1]
                if origin_gap > target_gap + 1.0:
                    entry = (progress, vehicle.creation_id, vehicle)
                    for sub in self._footprint(vehicle):
                        entries = lane_maps[road][sub]
                        index = bisect.bisect_left(entries, entry)
                        if index < len(entries) and entries[index] == entry:
                            entries.pop(index)
                    vehicle.lane, vehicle.lane_change_from = origin_lane, vehicle.lane
                    for sub in self._footprint(vehicle):
                        bisect.insort(lane_maps[road][sub], entry)
                    vehicle.gap_path = None
                    vehicle.start_lateral_shift = cur
                    vehicle.target_lateral_shift = origin
                    vehicle.lane_change_progress = 0.0
                    vehicle.lateral_duration = vehicle.lane_change_duration(abs(origin - cur))
                    vehicle.time_since_lane_change = 0.0
                    self._axle_cache.clear()
                    self.four_wheel_gap.counts[(vehicle.kind, "aborted")] += 1
        four_profile = (self.four_wheel_gap.profiles[vehicle.kind]
                        if self.four_wheel_gap.enabled.get(vehicle.kind, False) else None)
        # A moving through rider may occupy a safe partial lateral offset inside
        # its existing legal corridor. It never changes lane ownership here.
        if (self.dynamic_filtering and vehicle.kind == "motorbike" and
                road == vehicle.in_road and vehicle.maneuver == "through" and
                (vehicle.lane_change_progress >= 1.0 or vehicle.dynamic_lateral) and
                (vehicle.speed >= 3.0 or vehicle.dynamic_lateral) and
                self._route_target_lane(vehicle) == vehicle.lane):
            stop_gap = self._stop_position(vehicle) - vehicle.position
            approach_limit = 20.0 if self._movement_is_green(vehicle.arm, vehicle.maneuver) else 35.0
            base = vehicle.lane * SUBLANE_WIDTH
            target = base
            if stop_gap > max(approach_limit, vehicle.speed * (vehicle.lateral_duration + DT) + 5.0):
                target = self._dynamic_lateral_target(vehicle, road, progress)
            # Only undo an offset that this maneuver owns. Keep the next
            # approach-to-junction transition inside its existing corridor.
            if ((vehicle.dynamic_lateral or abs(target - base) > 0.05) and
                    abs(target - vehicle.target_lateral_shift) > 0.05):
                vehicle.dynamic_lateral = abs(target - base) > 0.05
                vehicle.lane_change_from = -1
                vehicle.start_lateral_shift = vehicle.current_lateral_shift
                vehicle.target_lateral_shift = target
                vehicle.lane_change_progress = 0.0
                vehicle.lateral_duration = vehicle.lane_change_duration(
                    abs(target - vehicle.current_lateral_shift))
        if vehicle.lane_change_progress < 1.0:
            vehicle.time_since_lane_change += DT
            return
        if not road.endswith(("_in", "_out")):
            vehicle.time_since_lane_change += DT
            return
        stop_gap = (self._stop_position(vehicle) - vehicle.position
                    if road.endswith("_in") else math.inf)
        green = self._movement_is_green(vehicle.arm, vehicle.maneuver)
        # Slow motorcycles may filter through a red-light queue while there
        # is still room to finish the lateral movement before the stop line.
        queue_filter = (road.endswith("_in") and vehicle.occupied == 1 and
                        not green and 1.5 <= vehicle.speed <= 5.0 and
                        max(4.0, vehicle.speed * 1.1 + 1.0) < stop_gap <= 35.0)
        # Fill empty waiting positions inside the turn corridor on red.
        # Once green, discharge across the seam. Riders can spread again
        # on the connector when a yielding vehicle actually holds them.
        old_result = None
        if (self._negotiation is not None and self._negotiation.filter_enabled and
                road == vehicle.in_road and not green and
                vehicle.maneuver == "left" and vehicle.kind != "heavy" and
                self._route_target_lane(vehicle) == vehicle.lane and
                vehicle.speed <= 4.0 and 1.5 < stop_gap <= 35.0):
            old_result = self._neighbors(vehicle, vehicle.lane, lane_maps)
            leader, gap = old_result[:2]
            if (leader is not None and leader.speed < 1.0 and
                    gap <= self._negotiation.negotiator.p.group_gap):
                queue_filter = True
        turn_target = self._route_target_lane(vehicle)
        mandatory = road.endswith("_in") and vehicle.lane != turn_target
        if (self.uturn_retarget and vehicle.maneuver == "uturn" and
                road.endswith("_out") and vehicle.uturn_want != vehicle.uturn_exit):
            # Phase 3 of a retargeted U-turner (04/12/2026, MO_HINH_QUAY_DAU.md
            # 4.5): it left the junction nearer the median than the exit lane it
            # wants (``uturn_want``) and moves towards it one sublane at a time
            # with the ordinary lane change, gap checks and cooldown of a
            # mandatory move, never claiming a lane (``merge_wait`` is 0 on an
            # exit road). Blocked: it stays where it is, or when the lane does
            # not exist.
            want = max(0, self._lane_count(road, vehicle.kind) - vehicle.occupied - vehicle.uturn_want)
            if want != vehicle.lane:
                turn_target = want
                mandatory = True
        # Gap seeking: a slow rider held by a slow leader looks one or two
        # sublanes either side for more free road ahead, standing or not,
        # on red or on green. On green the move must end well before the
        # line, where the junction negotiation takes over its band.
        seek = False
        four_seek = False
        if (four_profile is not None and not mandatory and road == vehicle.in_road
                and vehicle.speed <= four_profile.speed and not vehicle.junction_entry_token
                and vehicle.time_since_lane_change >= four_profile.cooldown
                and 2.0 < stop_gap <= four_profile.reach):
            old_result = self._neighbors(vehicle, vehicle.lane, lane_maps)
            if old_result[0] is not None and old_result[0].speed < 2.0 and old_result[1] <= four_profile.leader_gap:
                queue_filter = seek = four_seek = True
                self.four_wheel_gap.counts[(vehicle.kind, "opportunities")] += 1
        best_path = None
        if (self.gap_seek and self.mode == "safe" and not queue_filter and
                not mandatory and road == vehicle.in_road and
                vehicle.occupied == 1 and vehicle.maneuver != "right" and
                vehicle.speed <= GAP_SEEK_SPEED and not vehicle.junction_entry_token and
                vehicle.time_since_lane_change >= 0.8 and stop_gap <= self.gap_seek_range and
                stop_gap > max(GAP_SEEK_GREEN_ROOM if green else 1.5,
                               vehicle.speed * 1.1 + 1.0)):
            if old_result is None:
                old_result = self._neighbors(vehicle, vehicle.lane, lane_maps)
            leader, gap = old_result[:2]
            if (leader is not None and leader.speed < 2.0 and gap <= GAP_SEEK_LEADER and
                    gap + 1.5 < stop_gap):
                queue_filter = seek = True
        if mandatory and vehicle.merge_wait >= MERGE_PATIENCE:
            step = 1 if turn_target > vehicle.lane else -1
            vehicle.merge_claim_shift = (vehicle.lane + step +
                                         (vehicle.occupied - 1) / 2.0) * SUBLANE_WIDTH
        else:
            vehicle.merge_claim_shift = math.nan
        # A right turner (permissive on red) queued right behind a body of
        # another movement that is held at its red may move over inside its
        # own corridor to pass it: a through vehicle whose change out of the
        # corridor froze half-way, or a through queue reaching into the
        # corridor, otherwise kept the right turns standing for a whole red
        # (28/11/2026 sweep, x1.1). Only sublanes of its own corridor qualify.
        corridor_pass = False
        if (self.mode == "safe" and road.endswith("_in") and not mandatory and
                not queue_filter and vehicle.maneuver == "right" and
                vehicle.speed < 3.0 and stop_gap <= 40.0):
            if old_result is None:
                old_result = self._neighbors(vehicle, vehicle.lane, lane_maps)
            held = old_result[0]
            corridor_pass = (held is not None and old_result[1] < 3.0 and
                             held.speed < 0.5 and held.maneuver != "right" and
                             held.road == road and
                             not self._movement_is_green(held.arm, held.maneuver))
            if not corridor_pass:
                vehicle.time_since_lane_change += DT
                self._neighbors_reuse = (vehicle, vehicle.lane, old_result)
                return
        if vehicle.speed < 3.0 and not queue_filter and not mandatory and not corridor_pass:
            vehicle.time_since_lane_change += DT
            return
        if (road.endswith("_in") and not queue_filter and not mandatory and
                not corridor_pass and stop_gap <=
                max(20.0, vehicle.speed * (vehicle.lateral_duration + DT) + 5.0)):
            vehicle.time_since_lane_change += DT
            return
        if old_result is None:
            old_result = self._neighbors(vehicle, vehicle.lane, lane_maps)
        old_leader, old_gap, old_follower, _ = old_result
        # On the early returns below nothing the query depends on changes,
        # so ``_move`` reuses this result for its own query of the same lane.
        reuse = (vehicle, vehicle.lane, old_result)
        overlap = old_gap < 0
        if (not mandatory and not queue_filter and not corridor_pass and not overlap and
                old_gap < vehicle.gap + vehicle.speed * vehicle.headway):
            vehicle.time_since_lane_change += DT
            self._neighbors_reuse = reuse
            return
        if not overlap and not mandatory and not queue_filter and not corridor_pass:
            if (old_gap > max(25.0, vehicle.speed * 3.0) or
                    old_leader is None or old_leader.speed >= 0.92 * vehicle.desired or
                    (road.endswith("_in") and vehicle.maneuver != "through" and
                     self._stop_position(vehicle) - vehicle.position <= 40.0)):
                vehicle.time_since_lane_change += DT
                vehicle.leading_distance = old_gap
                vehicle.leading_speed = old_leader.speed if old_leader else 0.0
                self._neighbors_reuse = reuse
                return
        if not overlap and vehicle.time_since_lane_change < (
                0.8 if mandatory or queue_filter or corridor_pass else
                (self.moto_lc_cooldown if vehicle.occupied == 1 else 4.0)):
            vehicle.time_since_lane_change += DT
            vehicle.leading_distance = old_gap
            vehicle.leading_speed = old_leader.speed if old_leader else 0.0
            self._neighbors_reuse = reuse
            return
        old_leader_speed = old_leader.speed if old_leader else 0.0
        old_acc = (-sys.float_info.max if overlap else
                   self._idm(vehicle, old_gap, old_leader_speed,
                             self._road_jam_gap(vehicle, old_leader, old_gap)))
        vehicle.leading_distance = old_gap
        vehicle.leading_speed = old_leader_speed
        best_lane, best_gain = vehicle.lane, 0.0
        best_leader, best_front_gap = old_leader, old_gap
        min_gain = 0.5 if mandatory else (1.5 if queue_filter or corridor_pass else 0.8)
        last_lane = self._lane_count(road, vehicle.kind) - vehicle.occupied
        offsets = (-1, 1)
        scan = (self.approach_scan_reach > 1 and not queue_filter and not mandatory and
                not corridor_pass and vehicle.occupied == 1 and road == vehicle.in_road and
                vehicle.maneuver == "through")
        if scan:
            offsets = tuple(o for k in range(1, self.approach_scan_reach + 1) for o in (-k, k))
        elif (self.cars_in_lanes and vehicle.occupied > 1 and vehicle.maneuver == "through" and
                road == vehicle.in_road and not mandatory and not queue_filter):
            offsets = tuple(k - vehicle.lane for k in self._lane_positions(
                road, vehicle.occupied, *self._corridor(road, vehicle.kind, vehicle.occupied,
                                                        "through"))
                if 0 < abs(k - vehicle.lane) <= LANE_SUBLANES)
        left_queue = (queue_filter and not mandatory and
                      (vehicle.maneuver == "left" or seek))
        kerb_open = None
        if left_queue:
            offsets = (-1, 1, -2, 2)
            if seek and not four_seek and self.gap_seek_reach > 2:
                offsets = tuple(o for k in range(1, self.gap_seek_reach + 1) for o in (-k, k))
        for offset in offsets:
            lane = vehicle.lane + offset
            if not 0 <= lane <= last_lane:
                continue
            if road.endswith("_in"):
                old_lane = vehicle.lane
                vehicle.lane = lane
                route_valid = self._route_target_lane(vehicle) == lane
                vehicle.lane = old_lane
                if not route_valid and not mandatory:
                    if four_seek:
                        self.four_wheel_gap.reject(vehicle, "route")
                    continue
                if (self.kerb_on_green and lane < vehicle.lane and vehicle.occupied == 1 and
                        vehicle.maneuver == "through" and
                        lane < self._corridor(road, "motorbike", 1, "through")[0]):
                    if kerb_open is None:
                        kerb_open = self._kerb_open(vehicle, road, progress, stop_gap)
                    if not kerb_open:
                        continue
            if mandatory and abs(lane - turn_target) >= abs(vehicle.lane - turn_target):
                continue
            leader, front_gap, follower, back_gap = self._neighbors(vehicle, lane, lane_maps)
            front_required = (vehicle.gap + vehicle.speed * vehicle.headway +
                              (max(0.0, (vehicle.speed - leader.speed) * 1.2)
                               if leader is not None else 0.0))
            back_required = (follower.gap + follower.speed * follower.headway +
                             max(0.0, (follower.speed - vehicle.speed) * 1.5 + 1.0)
                             if follower is not None else 0.0)
            if mandatory and vehicle.merge_wait > 0.0:
                urgency = min(1.0, vehicle.merge_wait / MERGE_PATIENCE)
                front_required = ((1.0 - urgency) * front_required +
                                  urgency * vehicle.gap)
                if follower is not None:
                    # Minimum: the follower can still stop behind the merger.
                    # 5 cm tolerance: a courteous follower stops exactly at
                    # its jam gap, which must not count as "too close".
                    back_floor = follower.gap - 0.05 + follower.speed ** 2 / (
                        2.0 * max(4.0, 1.5 * follower.decel))
                    if follower.speed < 0.5 and vehicle.speed < 0.5:
                        # Both standing: bodies that do not overlap are enough.
                        # A follower that crept inside its own jam gap behind
                        # the claim otherwise blocks the merger for ever, and
                        # the merger, held at its buffer, blocks the approach.
                        back_floor = 0.0
                    back_required = ((1.0 - urgency) * back_required +
                                     urgency * back_floor)
            if seek and not four_seek and follower is not None and follower.speed < 1.0:
                # A rider slipping into a hole of a slow queue needs only the
                # jam gap of a (nearly) standing follower, as riders do.
                back_required = follower.gap + follower.speed * follower.headway
            if (corridor_pass and follower is not None and follower.speed < 0.5 and
                    vehicle.speed < 0.5):
                # Both standing: bodies that do not overlap are enough (as for
                # a waiting merger). A truck queued 1 m behind the right
                # turner, across both corridor sublanes, otherwise vetoed the
                # move for the whole red (seed 42000401 x1.3).
                back_required = 0.0
            if front_gap < front_required or back_gap < back_required:
                if four_seek:
                    self.four_wheel_gap.reject(
                        vehicle, "front_gap" if front_gap < front_required else "back_gap")
                continue
            if (queue_filter or corridor_pass) and (
                    min(front_gap, stop_gap) - min(old_gap, stop_gap) <= 1.5):
                if four_seek:
                    self.four_wheel_gap.reject(vehicle, "no_gain")
                continue
            cand_shift = (lane + (vehicle.occupied - 1) / 2.0) * SUBLANE_WIDTH
            if not mandatory and LATERAL_FORWARD_TIE:
                # A sideways move advances only with forward motion
                # (``_lateral_step``, 29/11/2026): start a voluntary one (lane
                # change, queue filtering) only while rolling at the start
                # speed of its type, and only if the vehicle can travel far
                # enough to finish it before it must stop behind its new
                # leader or at a red stop line. Otherwise it would stand
                # straddling two sublanes.
                if vehicle.speed < (LATERAL_START_SPEED_MOTO if vehicle.occupied == 1
                                    else LATERAL_START_SPEED_CAR):
                    continue
                travel = front_gap - vehicle.gap
                if leader is not None:
                    travel += leader.speed * leader.speed / (2.0 * max(leader.decel, 0.1))
                if not green:
                    travel = min(travel, stop_gap)
                tan_max = LATERAL_TAN_MOTO if vehicle.occupied == 1 else LATERAL_TAN_CAR
                if travel * tan_max < abs(cand_shift - vehicle.current_lateral_shift):
                    continue
            urgency = (min(1.0, vehicle.merge_wait / MERGE_PATIENCE)
                       if mandatory else 0.0)
            lo_lat = min(vehicle.current_lateral_shift, cand_shift)
            hi_lat = max(vehicle.current_lateral_shift, cand_shift)
            sweep_conflict = False
            sweep_time = (vehicle.lane_change_duration(hi_lat - lo_lat)
                          if left_queue or scan or abs(offset) > 1
                          else max(vehicle.lateral_duration, DT))
            reach_long = (vehicle.length + self._max_vehicle_length) / 2 + max(
                1.5, vehicle.gap, self._max_vehicle_gap) + 20.0 * sweep_time
            for other in self._nearby(road, progress - reach_long, progress + reach_long):
                if other is vehicle:
                    continue
                other_road, other_pos = self._neighbor_road_state.get(id(other), ("", 0.0))
                if other_road != road:
                    continue
                long_sep = abs(other_pos - progress) - (vehicle.length + other.length) / 2
                closing = max(0.0, (other.speed - vehicle.speed)
                              if other_pos < progress else
                              (vehicle.speed - other.speed))
                long_sep -= closing * sweep_time
                # Impatient mergers accept the smaller of the two jam gaps,
                # and any positive gap to a body that is standing like them.
                jam = (0.0 if vehicle.speed < 0.5 and other.speed < 0.5
                       else min(vehicle.gap, other.gap) - 0.05)
                # A gap seeker squeezes past other motorbikes as assertively
                # as an impatient merger (jam gaps only, none when both
                # stand), but keeps the normal margin to cars and long
                # bodies: sliding slowly past a truck's rear corner it
                # touched it (seed 2, 2,400 veh/h, tick 1,406).
                pair_urgency = 1.0 if seek and not four_seek and other.occupied == 1 else urgency
                if (seek and not four_seek and self.seek_standing_margin >= 0.0 and
                        vehicle.speed < 0.5 and other.speed < 0.5 and
                        long_sep >= self.seek_standing_margin):
                    continue
                if long_sep >= ((1.0 - pair_urgency) * max(1.5, vehicle.gap, other.gap) +
                                pair_urgency * jam):
                    continue
                other_lo = min(other.current_lateral_shift, other.target_lateral_shift)
                other_hi = max(other.current_lateral_shift, other.target_lateral_shift)
                if self._moving_away(vehicle.current_lateral_shift, cand_shift,
                                     other_lo, other_hi):
                    continue
                lat_gap = max(lo_lat - other_hi, other_lo - hi_lat, 0.0)
                if lat_gap < self._half_width(vehicle) + self._half_width(other) + LATERAL_CLEARANCE:
                    sweep_conflict = True
                    break
            if sweep_conflict:
                if four_seek:
                    self.four_wheel_gap.reject(vehicle, "sweep_conflict")
                continue
            leader_speed = leader.speed if leader else 0.0
            target_acc = self._idm(vehicle, front_gap, leader_speed,
                                   self._road_jam_gap(vehicle, leader, front_gap))
            follower_delta = 0.0
            if follower is not None and follower is not old_follower:
                # GAMA MOBIL: candidate follower delta is evaluated with
                # priorGap = backGap + vehicleLength + frontGap.
                # If candidate follower already has a closer leader on its current
                # lane (leading_distance < back_gap), follower_delta is 0.
                if getattr(follower, "leading_distance", math.inf) >= back_gap:
                    prior_gap = back_gap + vehicle.length + front_gap
                    after = self._idm(follower, back_gap, vehicle.speed)
                    # MOBIL's safety criterion limits the braking imposed on
                    # the new follower. A standing follower brakes for nobody;
                    # IDM merely reports a large negative value for a gap
                    # inside its jam distance, which vetoed every merge in
                    # front of a queue.
                    if after <= -2.5 and follower.speed >= 0.5:
                        if four_seek:
                            self.four_wheel_gap.reject(vehicle, "follower_braking")
                        continue
                    before = self._idm(follower, prior_gap, leader_speed)
                    follower_delta = after - before
            gain = (min(front_gap, stop_gap) - min(old_gap, stop_gap)
                    if queue_filter or corridor_pass else
                    target_acc - old_acc + 0.1 * follower_delta)
            if scan and abs(offset) > 1:
                gain -= 0.3 * (abs(offset) - 1)
            if seek and abs(offset) > 1:
                gain -= 0.25 * (abs(offset) - 2)
                # Of two equally good holes take the nearer one.
                gain -= 0.5
            if mandatory:
                gain += 2.0 + max(0.0, 40.0 - stop_gap) * 0.15
                if vehicle.merge_wait > 0.0:
                    # A waiting merger takes any safe gap closer to its corridor.
                    gain = max(gain, min_gain + 1e-3)
            candidate_path = None
            if four_seek:
                if gain <= max(four_profile.gain, best_gain):
                    self.four_wheel_gap.reject(vehicle, "no_gain")
                    continue
                candidate_path = self.four_wheel_gap.candidate(self, vehicle, lane, lane_maps, stop_gap)
                if candidate_path is None:
                    continue
            if gain > max(min_gain, best_gain):
                best_path = candidate_path
                best_lane, best_gain = lane, gain
                best_leader, best_front_gap = leader, front_gap
        if best_lane != vehicle.lane:
            if seek:
                self.gap_seek_moves += 1
            vehicle.dynamic_lateral = False
            vehicle.lane_change_from = vehicle.lane
            entry = (progress, vehicle.creation_id, vehicle)
            for sub in self._footprint(vehicle):
                entries = lane_maps[road][sub]
                index = bisect.bisect_left(entries, entry)
                if index < len(entries) and entries[index] == entry:
                    entries.pop(index)
            vehicle.lane = best_lane
            vehicle.lane_change_progress = 0.0
            for sub in self._footprint(vehicle):
                bisect.insort(lane_maps[road][sub], entry)
            vehicle.time_since_lane_change = 0.0
            vehicle.leading_distance = best_front_gap
            vehicle.leading_speed = best_leader.speed if best_leader else 0.0
            # Smooth Bézier lateral transition per Naseri et al. (2017) Section 3.1
            vehicle.start_lateral_shift = vehicle.current_lateral_shift
            vehicle.target_lateral_shift = (best_lane + (vehicle.occupied - 1) / 2.0) * SUBLANE_WIDTH
            vehicle.lane_change_progress = 0.0
            lateral_dist = abs(vehicle.target_lateral_shift - vehicle.start_lateral_shift)
            vehicle.lateral_duration = vehicle.lane_change_duration(lateral_dist)
            vehicle.gap_path = best_path
            if best_path is not None:
                vehicle.lateral_duration = best_path.distance / max(0.5, vehicle.speed)
                self.four_wheel_gap.counts[(vehicle.kind, "started")] += 1
        else:
            if four_seek:
                # A rejected optional manoeuvre must not suppress an existing
                # MOBIL/queue decision. Re-evaluate once with this add-on off;
                # no lane map or vehicle motion was committed above.
                self.four_wheel_gap.enabled[vehicle.kind] = False
                try:
                    return self._choose_lane(vehicle, lane_maps)
                finally:
                    self.four_wheel_gap.enabled[vehicle.kind] = True
            self._neighbors_reuse = reuse
            vehicle.time_since_lane_change += DT

    def _look_past_leader(self, vehicle, leader, road, progress, scale, acceleration):
        """IDM response to a standing or crawling body further ahead in the vehicle's own
        path, past a leader that still moves.

        ``_queue_anticipation_acceleration`` asks what is ahead of the *leader*. A leader
        a few centimetres further to the side can pass a car that stands between two
        lanes, and the rider behind it saw that car only then, 6 m ahead at 11 m/s: the
        body guard stopped it dead (23/12/2026)."""
        reach = (vehicle.speed * vehicle.speed / (2.0 * max(1.0, vehicle.decel)) +
                 vehicle.speed * vehicle.headway + 5.0)
        slow = min(2.0, vehicle.speed - 1.0)
        for other in self._nearby(road, progress, progress + reach / scale):
            if other is vehicle or other is leader or other.speed >= slow:
                continue
            state = self._neighbor_road_state.get(id(other))
            if state is None or state[0] != road:
                continue
            bumper = state[1] - progress - (vehicle.length + other.length) / 2.0
            if (bumper < 0.0 or bumper * scale > reach or
                    abs(vehicle.target_lateral_shift - other.current_lateral_shift) >=
                    vehicle.half_width + other.half_width + LATERAL_CLEARANCE):
                continue
            clearance = max(self.standstill_clearance, vehicle.gap, other.gap)
            acceleration = min(acceleration, self._idm(
                vehicle, (bumper - (clearance - vehicle.gap)) * scale, other.speed))
        return acceleration

    def _queue_anticipation_acceleration(self, vehicle, leader, gap, scale,
                                         lane_maps, road, is_in_road,
                                         acceleration):
        """React to a moving motorcycle leader closing on a same-lane queue."""
        if not (getattr(self, "queue_anticipation", False) and
                self.mode == "safe" and vehicle.kind == "motorbike" and
                is_in_road and leader is not None and leader.speed >= 1.0):
            return acceleration
        leader_state = self._neighbor_road_state.get(id(leader))
        if leader_state is None:
            return acceleration
        leader_road, leader_position = leader_state
        if leader_road != road or not leader_road.endswith("_in"):
            return acceleration
        visible_distance = (
            vehicle.speed * vehicle.speed / (2.0 * max(1.0, vehicle.decel)) +
            vehicle.speed * vehicle.headway +
            leader.speed * leader.speed / (2.0 * max(1.0, leader.decel)) +
            leader.speed * leader.headway + leader.length)
        if gap * scale > visible_distance:
            return acceleration
        next_leader, next_gap, _, _ = self._neighbors(
            leader, leader.lane, lane_maps,
            shift=leader.current_lateral_shift)
        if next_leader is not None:
            next_state = self._neighbor_road_state.get(id(next_leader))
            # A claimed future merge lane can be returned by ``_neighbors``.
            # It only counts as the actual queue if the body itself intersects
            # the leader's current lateral path on this same approach.
            if (next_state is None or next_state[0] != leader_road or
                    abs(leader.current_lateral_shift -
                        next_leader.current_lateral_shift) >=
                    self._interaction_reach(leader, next_leader,
                                            next_state[1], leader_position)):
                next_leader, next_gap = None, math.inf
        if not (next_leader is not None and next_gap >= 0.0 and
                next_leader.speed < 2.0 and
                leader.speed - next_leader.speed >= 1.0):
            return acceleration
        # The slow vehicle must be within the moving leader's comfortable
        # stopping range; this avoids reacting to an unrelated distant queue.
        closing_distance = (leader.speed * leader.speed /
                            (2.0 * max(1.0, leader.decel)) +
                            leader.speed * leader.headway)
        if next_gap * scale > closing_distance:
            return acceleration
        queue_gap = gap * scale + leader.length + next_gap * scale
        return min(acceleration,
                   self._idm(vehicle, queue_gap, next_leader.speed))

    def _gama_idm_params(self, vehicle):
        return GamaIDMParams(
            time_headway=vehicle.headway,
            max_acceleration=vehicle.accel,
            max_deceleration=vehicle.decel,
            desired_speed=vehicle.desired,
            min_safety_distance=vehicle.gap,
            delta=4.0,
            speed_coeff=1.0)

    def _gama_road_limit(self, road):
        return (40.0 if self.roads[road]["kind"] == "connector" else 60.0) / 3.6

    def _choose_lane_gama(self, vehicle, lane_maps):
        """Apply tagged GAMA 2025.6.4 IDM/MOBIL rules on current lane maps."""
        road, progress = self._neighbor_road_state[id(vehicle)]
        current_leader, current_gap, current_follower, current_back_gap = self._neighbors(
            vehicle, vehicle.lane, lane_maps)
        # Utils.findLeader/findFollower use 1e6 m when there is no neighbor.
        current_gap = 1e6 if current_gap == math.inf else current_gap
        old_acc = (-sys.float_info.max if current_gap < 0 else gama_idm_acceleration(
            speed=vehicle.speed,
            leading_speed=current_leader.speed if current_leader else 0.0,
            gap=current_gap, params=self._gama_idm_params(vehicle),
            road_max_speed=self._gama_road_limit(road)))
        green = self._movement_is_green(vehicle.arm, vehicle.maneuver)
        candidates = {}
        upper = self._lane_count(road, vehicle.kind) - vehicle.occupied
        lower = max(0, vehicle.lane - 1)
        upper = min(upper, vehicle.lane + 1)
        for lane in range(lower, upper + 1):
            if lane == vehicle.lane:
                continue
            leader, front_gap, follower, back_gap = self._neighbors(vehicle, lane, lane_maps)
            candidates[lane] = GamaCandidate(
                front_gap=1e6 if front_gap == math.inf else front_gap,
                leader_speed=leader.speed if leader else 0.0,
                follower_id=id(follower) if follower else None,
                back_gap=1e6 if back_gap == math.inf else back_gap,
                follower_speed=follower.speed if follower else 0.0,
                follower_leading_distance=(follower.leading_distance if follower else math.inf),
                follower_params=self._gama_idm_params(follower) if follower else self._gama_idm_params(vehicle),
                follower_road_max_speed=self._gama_road_limit(road))
        result = gama_choose_lane(
            current_lane=vehicle.lane,
            lane_count=self._lane_count(road, vehicle.kind),
            lanes_occupied=vehicle.occupied,
            speed=vehicle.speed,
            vehicle_length=vehicle.length,
            current_gap=current_gap,
            current_leader_speed=current_leader.speed if current_leader else 0.0,
            current_follower_id=id(current_follower) if current_follower else None,
            current_time_since_lane_change=vehicle.time_since_lane_change,
            timestep=DT,
            vehicle_params=self._gama_idm_params(vehicle),
            candidates=candidates,
            mobil=GamaMobilParams(
                politeness=0.1, safe_deceleration=4.0,
                acceleration_threshold=0.5, acceleration_bias=0.25,
                right_side_driving=True, lane_change_limit=1, cooldown=4.0),
            road_max_speed=self._gama_road_limit(road))
        vehicle.time_since_lane_change = result.time_since_lane_change
        if result.lane != vehicle.lane and vehicle.gama_entered:
            old_lane = vehicle.lane
            entry = (progress, vehicle.creation_id, vehicle)
            for sub in range(old_lane, old_lane + vehicle.occupied):
                entries = lane_maps[road][sub]
                index = bisect.bisect_left(entries, entry)
                if index < len(entries) and entries[index] == entry:
                    entries.pop(index)
            vehicle.lane = result.lane
            if vehicle.gama_entered:
                for sub in range(vehicle.lane, vehicle.lane + vehicle.occupied):
                    bisect.insort(lane_maps[road][sub], entry)
            vehicle.lane_change_from = old_lane
            vehicle.lane_change_progress = 1.0
            vehicle.current_lateral_shift = (vehicle.lane + (vehicle.occupied - 1) / 2.0) * SUBLANE_WIDTH
            vehicle.start_lateral_shift = vehicle.target_lateral_shift = vehicle.current_lateral_shift
        selected_lane = result.lane
        new_leader, new_gap, _, _ = self._neighbors(vehicle, selected_lane, lane_maps)
        vehicle.leading_distance = 1e6 if new_gap == math.inf else new_gap
        vehicle.leading_speed = new_leader.speed if new_leader else 0.0
        return result

    @cython.annotation_typing(True)
    def _road_state(self, vehicle: Vehicle):
        # Road names are precomputed per vehicle (``Vehicle.__post_init__``);
        # this is the hottest function of the simulator.
        road = vehicle.road
        in_road, conn_road = vehicle.in_road, vehicle.conn_road
        if road:
            if road == in_road and vehicle.position > vehicle.approach_end:
                road = vehicle.road = conn_road
            elif road == conn_road and vehicle.position > vehicle.connector_end:
                road = vehicle.road = vehicle.out_road
        if not road:
            if vehicle.position <= vehicle.approach_end:
                road = vehicle.road = in_road
            elif vehicle.position <= vehicle.connector_end:
                road = vehicle.road = conn_road
            else:
                road = vehicle.road = vehicle.out_road
        if road == in_road:
            return road, vehicle.position
        if road == conn_road:
            return road, vehicle.position - vehicle.approach_end
        return road, vehicle.position - vehicle.connector_end

    @staticmethod
    def _overlap(a, a_lane, b):
        return a_lane < b.lane + b.occupied and b.lane < a_lane + a.occupied

    @cython.annotation_typing(True)
    def _neighbors(self, vehicle: Vehicle, lane, lane_maps, shift=None):
        front: cython.double
        back: cython.double
        front_distance: cython.double
        back_distance: cython.double
        distance: cython.double
        other_position: cython.double
        p_other: cython.double
        other: Vehicle
        gap: cython.double
        reach: cython.double
        pair_length: cython.double
        reach_len: cython.double
        position: cython.double
        candidate_shift: cython.double
        v_length: cython.double
        v_sweep: cython.double
        v_half: cython.double
        k: cython.Py_ssize_t
        start: cython.Py_ssize_t
        index: cython.Py_ssize_t
        ahead: cython.Py_ssize_t
        behind: cython.Py_ssize_t
        road, position = self._neighbor_road_state[id(vehicle)]
        candidate_shift = ((lane + (vehicle.occupied - 1) / 2.0) * SUBLANE_WIDTH
                           if shift is None else shift)
        def lateral_interacts(other, other_position=None):
            if self.mode != "safe":
                return True
            reach = self._interaction_reach(vehicle, other, other_position, position)
            if abs(candidate_shift - other.current_lateral_shift) < reach:
                return True
            # A claimed merge counts as a leader only when the merger is
            # fully ahead (same rule as ``consider`` below). A vehicle already
            # alongside keeps going so the merger can slot in behind it;
            # otherwise the two wait for each other for ever.
            if (other_position is not None and other_position - position <
                    (vehicle.length + other.length) / 2):
                return False
            # Nor when it can no longer yield with ordinary braking: a car
            # whose claim moved into the next sublane as it finished a change
            # stopped a rider at 7.7 m/s 1 m behind in one tick (01/12/2026).
            if (other_position is not None and vehicle.speed * vehicle.speed > 2.0 * vehicle.decel *
                    (other_position - position - (vehicle.length + other.length) / 2)):
                return False
            return abs(candidate_shift - other.merge_claim_shift) < reach
        leader = follower = None
        front = back = math.inf
        front_distance = back_distance = math.inf
        for sublane in range(lane, lane + vehicle.occupied):
            entries = lane_maps[road][sublane]
            index = bisect.bisect_left(entries, (position, -1))
            ahead = index
            while ahead < len(entries) and (entries[ahead][2] is vehicle or
                                            not lateral_interacts(entries[ahead][2],
                                                                  entries[ahead][0])):
                ahead += 1
            if ahead < len(entries):
                other_position, _, other = entries[ahead]
                distance = other_position - position
                if distance < front_distance:
                    front_distance = distance
                    leader = other
                    front = distance - (vehicle.length + other.length) / 2
            behind = index - 1
            while behind >= 0 and (entries[behind][2] is vehicle or
                                   not lateral_interacts(entries[behind][2])):
                behind -= 1
            if behind >= 0:
                other_position, _, other = entries[behind]
                distance = position - other_position
                if distance < back_distance:
                    back_distance = distance
                    follower = other
                    back = distance - (vehicle.length + other.length) / 2
        if self.mode == "safe":
            # ``shift`` lets the caller query the body's actual lateral
            # position (mid lane change / after a seam) instead of the sublane
            # centre; the resolver and the lateral checks use that position.
            candidate_shift = ((lane + (vehicle.occupied - 1) / 2.0) * SUBLANE_WIDTH
                               if shift is None else shift)
            half_width = self._half_width(vehicle)

            def consider(other):
                # Returns the live road-relative delta when ``other`` interacts
                # with the candidate sublane, else None (original predicate).
                other_road, other_position = self._road_state(other)
                if other_road != road:
                    return None
                reach = self._interaction_reach(vehicle, other, other_position, position)
                if abs(candidate_shift - other.current_lateral_shift) >= reach:
                    # Courtesy: a claimed merge ahead counts as a leader.
                    # Only when the merger is fully ahead; a vehicle already
                    # alongside keeps going so the merger can slot in behind.
                    if not (other_position - position >= (vehicle.length + other.length) / 2
                            and abs(candidate_shift - other.merge_claim_shift) < reach
                            and vehicle.speed * vehicle.speed <= 2.0 * vehicle.decel *
                            (other_position - position - (vehicle.length + other.length) / 2)):
                        return None
                return other_position - position

            # Leader/follower = smallest bumper gap (not centre distance):
            # a short motorbike whose centre is nearer must not hide a longer
            # car whose rear is closer (11/11 audit, _neighbors).
            reach_len = (vehicle.length + self._max_vehicle_length) / 2

            def offer(other, delta):
                nonlocal leader, front, follower, back
                if delta >= 0:
                    gap = delta - (vehicle.length + other.length) / 2
                    if gap < front:
                        leader, front = other, gap
                else:
                    gap = -delta - (vehicle.length + other.length) / 2
                    if gap < back:
                        follower, back = other, gap

            road_index = (self._road_index.get(road)
                          if getattr(self, "_road_index", None) is not None else None)
            if road_index is None:
                pool = self.vehicles
            else:
                # Outward scans in progress order; stop once even the longest
                # vehicle could not beat the best gap found (+ margin).
                # ``consider`` and ``offer`` are inlined in the two scans
                # (same arithmetic, same order): they ran ~2,000 times a tick.
                entries = road_index.entries
                start = bisect.bisect_left(entries, (position - INDEX_MARGIN, -1))
                v_half, v_sweep, v_length = vehicle.half_width, vehicle.body_sweep, vehicle.length
                for k in range(start, len(entries)):
                    p_other, _, other = entries[k]
                    if p_other - position - reach_len >= front + INDEX_MARGIN:
                        break
                    if other is vehicle:
                        continue
                    other_road, other_position = _vehicle_road_state(other)
                    if other_road != road:
                        continue
                    reach = v_half + other.half_width + LATERAL_CLEARANCE
                    pair_length = (v_length + other.length) / 2
                    if v_sweep or other.body_sweep:
                        if abs(other_position - position) >= pair_length:
                            reach += v_sweep + other.body_sweep
                    if abs(candidate_shift - other.current_lateral_shift) >= reach:
                        if not (other_position - position >= pair_length
                                and abs(candidate_shift - other.merge_claim_shift) < reach
                                and vehicle.speed * vehicle.speed <= 2.0 * vehicle.decel *
                                (other_position - position - pair_length)):
                            continue
                    delta = other_position - position
                    if delta >= 0:
                        gap = delta - pair_length
                        if gap < front:
                            leader, front = other, gap
                    else:
                        gap = -delta - pair_length
                        if gap < back:
                            follower, back = other, gap
                for k in range(start - 1, -1, -1):
                    p_other, _, other = entries[k]
                    if position - p_other - reach_len >= back + INDEX_MARGIN:
                        break
                    if other is vehicle:
                        continue
                    other_road, other_position = _vehicle_road_state(other)
                    if other_road != road:
                        continue
                    reach = v_half + other.half_width + LATERAL_CLEARANCE
                    pair_length = (v_length + other.length) / 2
                    if v_sweep or other.body_sweep:
                        if abs(other_position - position) >= pair_length:
                            reach += v_sweep + other.body_sweep
                    if abs(candidate_shift - other.current_lateral_shift) >= reach:
                        if not (other_position - position >= pair_length
                                and abs(candidate_shift - other.merge_claim_shift) < reach
                                and vehicle.speed * vehicle.speed <= 2.0 * vehicle.decel *
                                (other_position - position - pair_length)):
                            continue
                    delta = other_position - position
                    if delta >= 0:
                        gap = delta - pair_length
                        if gap < front:
                            leader, front = other, gap
                    else:
                        gap = -delta - pair_length
                        if gap < back:
                            follower, back = other, gap
                pool = self._exited_this_tick
            for other in pool:
                if other is not vehicle:
                    delta = consider(other)
                    if delta is not None:
                        offer(other, delta)
            if leader is not None:
                front_distance = front + (vehicle.length + leader.length) / 2
            if follower is not None:
                back_distance = back + (vehicle.length + follower.length) / 2
        if follower is None and road == vehicle.conn_road:
            # On a connector, GAMA's follower search crosses its source node
            # and checks vehicles approaching on the incoming road.
            source_road = vehicle.in_road
            source = self.roads[source_road]
            for sublane in range(lane, lane + vehicle.occupied):
                if sublane >= self._lane_count(source_road, vehicle.kind):
                    continue
                entries = lane_maps.get(source_road, [])[sublane:sublane + 1]
                if not entries or not entries[0]:
                    continue
                ordered = entries[0]
                index = bisect.bisect_left(ordered, (source["length"], math.inf))
                if not index:
                    continue
                other_position, _, other = ordered[index - 1]
                distance = source["length"] - other_position + position
                if distance < back_distance:
                    back_distance = distance
                    follower = other
                    back = distance - (vehicle.length + other.length) / 2
        if (self.mode == "safe" and road == vehicle.out_road and
                position < EXIT_FOLLOWER_REACH):
            # Just past the exit seam the vehicles still on the connectors
            # into this exit follow it too: a rider that changed sublane
            # 0.2 m into the exit, 8 m ahead of a truck at 9.4 m/s still on
            # its connector, stopped the truck in one tick (01/12/2026).
            for conn in self._exit_feeders(road):
                conn_length = self.roads[conn]["length"]
                pool = (self._nearby(conn, conn_length - EXIT_FOLLOWER_REACH,
                                     conn_length + INDEX_MARGIN)
                        if getattr(self, "_road_index", None) is not None
                        else self.vehicles)
                for other in pool:
                    if other is vehicle:
                        continue
                    other_road, other_progress = self._road_state(other)
                    if other_road != conn or other_progress < conn_length - EXIT_FOLLOWER_REACH:
                        continue
                    seam_progress, other_shift = self._continuous_seam_pose(
                        conn, road, other.current_lateral_shift)
                    distance = position - (other_progress - conn_length + seam_progress)
                    if distance <= 0.0 or distance >= back_distance:
                        continue
                    reach = vehicle.half_width + other.half_width + LATERAL_CLEARANCE
                    if abs(candidate_shift - other_shift) >= reach:
                        continue
                    back_distance = distance
                    follower = other
                    back = distance - (vehicle.length + other.length) / 2
        if leader is None:
            next_road = None
            if road == vehicle.in_road:
                green = self._green_for(vehicle)
                if green or (self.mode == "gama_2025_6_4" and not vehicle.gama_entered):
                    next_road = vehicle.conn_road
                else:
                    if self.mode == "gama_2025_6_4" and vehicle.gama_entered:
                        front = vehicle.approach_end - vehicle.position + vehicle.gap
                    elif self.mode == "safe":
                        front = self._stop_position(vehicle) - vehicle.position + vehicle.gap
            elif road == vehicle.conn_road:
                next_road = vehicle.out_road
            elif (self.mode == "gama_2025_6_4" and
                  road == vehicle.out_road):
                # Tagged Utils.findLeader returns a virtual target-node leader
                # when the vehicle has no next road (the final exit segment).
                front = self.roads[road]["length"] - position + vehicle.gap
            if next_road in lane_maps:
                next_lane = self._mapped_lane(vehicle, lane, road, next_road)
                seam_shift = (self._continuous_seam_pose(
                    road, next_road, vehicle.current_lateral_shift)[1]
                    if self.mode == "safe" else 0.0)
                for sublane in range(next_lane, next_lane + vehicle.occupied):
                    entries = lane_maps[next_road][sublane]
                    for other_position, _, other in entries:
                        if self.mode == "safe":
                            reach = self._interaction_reach(
                                vehicle, other,
                                self.roads[road]["length"] + other_position, position)
                            claim_interacts = (math.isfinite(other.merge_claim_shift) and
                                               abs(seam_shift - other.merge_claim_shift) < reach)
                            if (abs(seam_shift - other.current_lateral_shift) >= reach and
                                    not claim_interacts):
                                continue
                        distance = (self.roads[road]["length"] - position +
                                    other_position)
                        if distance < front_distance:
                            front_distance = distance
                            leader = other
                            front = distance - (vehicle.length + other.length) / 2
                        break
        return leader, front, follower, back

    @cython.annotation_typing(True)
    def _road_jam_gap(self, vehicle, leader, gap):
        """Jam distance behind ``leader`` on an approach or exit road: the one
        the movement guard keeps (``consistent_jam_gap``). Behind a body that
        is not slower and already nearer than that, the vehicle's own."""
        if not self.consistent_jam_gap or leader is None:
            return None
        jam = max(self.standstill_clearance, vehicle.gap, leader.gap)
        if leader.speed >= vehicle.speed and gap < jam:
            return None
        return jam

    def _idm(self, vehicle: Vehicle, gap, leader_speed, jam=None):
        road_limit: cython.double
        curve_cap: cython.double
        limit: cython.double
        stop_gap: cython.double
        desired_gap: cython.double
        interaction: cython.double
        result: cython.double
        if self.mode == "gama_2025_6_4":
            road, _ = self._neighbor_road_state.get(id(vehicle), (vehicle.road, 0.0))
            if gap == math.inf:
                gap = 1e6
            return gama_idm_acceleration(
                speed=vehicle.speed, leading_speed=leader_speed, gap=gap,
                params=self._gama_idm_params(vehicle),
                road_max_speed=self._gama_road_limit(road))
        if gap == math.inf:
            cached = self._free_idm_cache.get(id(vehicle))
            if cached is not None:
                return cached
        road_limit = (self._box_speed(vehicle.arm) if vehicle.approach_end <= vehicle.position <
                      vehicle.connector_end else 60.0 / 3.6)
        curve_cap = self._curve_speed_cap(vehicle)
        if self.driver_box_speed:
            factor = self._driver_factor(vehicle)
            curve_cap *= factor
            if vehicle.approach_end <= vehicle.position < vehicle.connector_end:
                road_limit *= factor
        if (self.clearing_speed > road_limit and
                vehicle.approach_end <= vehicle.position < vehicle.connector_end and
                not self._movement_is_green(vehicle.arm, vehicle.maneuver)):
            if curve_cap >= road_limit - 1e-6:
                curve_cap = self.clearing_speed
            road_limit = self.clearing_speed
        if self._creep_caps:
            # A U-turner that creeps towards a blocked zone or into a claimed
            # one (05/12/2026, ``uturn_creep_claim``): slow, like a curve.
            creep_cap = self._creep_caps.get(vehicle.creation_id)
            if creep_cap is not None and creep_cap < curve_cap:
                curve_cap = creep_cap
        limit = min(vehicle.desired, road_limit, curve_cap)
        if jam is None:
            jam = vehicle.gap
        if vehicle.position < vehicle.approach_end:
            green = self._green_for(vehicle)
            if ((not green and vehicle.position <= self._stop_position(vehicle) + 1e-8)
                    or self._route_target_lane(vehicle) != vehicle.lane):
                stop_gap = self._stop_position(vehicle) - vehicle.position + vehicle.gap
                if stop_gap - vehicle.gap < gap - jam:
                    gap, leader_speed, jam = stop_gap, 0.0, vehicle.gap
        desired_gap = jam + max(
            0.0, vehicle.speed * vehicle.headway +
            vehicle.speed * (vehicle.speed - leader_speed) /
            (2 * math.sqrt(vehicle.accel * vehicle.decel)))
        interaction = (desired_gap / gap) ** 2 if gap > 0 else math.inf
        result = vehicle.accel * (1 - (vehicle.speed / max(limit, 1e-6)) ** 4 - interaction)
        if vehicle.speed > curve_cap:
            # IDM's free term only eases a vehicle back to its limit; the
            # curve cap falls at ``curve_decel`` along the path, so track it
            # with the vehicle's comfortable braking.
            result = min(result, max(-vehicle.decel, (curve_cap - vehicle.speed) / DT))
        # No tyre delivers the unbounded braking IDM asks for at tiny gaps.
        result = max(result, -self.max_decel)
        if gap == math.inf:
            self._free_idm_cache[id(vehicle)] = result
        return result

    def _measure(self):
        self.queue_time_integral += sum(v.speed * 3.6 < 1 for v in self.vehicles) * DT
        self.system_time_integral += len(self.vehicles) * DT
        self.weighted_delay_integral += sum(
            1 - min(1.0, v.speed / v.desired) for v in self.vehicles) * DT
        used = {arm: set() for arm in ARMS}
        for v in self.vehicles:
            if ((v.road == v.in_road or not v.road)
                    and 0 <= v.approach_end - v.position <= 1.5):
                used[v.arm].update(range(v.lane, v.lane + v.occupied))
        for arm in ARMS:
            self.front_row_max[arm] = max(self.front_row_max[arm], len(used[arm]))
        if self.observation_zone > 0:
            self._measure_zone()

    def step(self, cycles=1):
        if not isinstance(cycles, int) or cycles < 0:
            raise ValueError("cycles must be a non-negative integer")
        for _ in range(cycles):
            self.cycle += 1
            self._corridor_memo = {}
            self._advance_signal()
            self._spawn()
            self._measure()
            self._move()
            self._corridor_memo = None
        return self.snapshot()

    def snapshot(self):
        result = {"cycle": self.cycle, "time_sec": round(self.cycle * DT, 3),
                  "phase": self.phase, "created": self.created, "passed": self.passed,
                  "active": len(self.vehicles), "green_ticks": self.green_ticks,
                  "queue": sum(v.speed * 3.6 < 1 for v in self.vehicles),
                  "queue_time_integral": round(self.queue_time_integral, 3),
                  "phase_remaining_sec": round(self._phase_remaining(), 2)}
        result.update(system_time_integral=round(self.system_time_integral, 3),
                      weighted_delay_integral=round(self.weighted_delay_integral, 3),
                      dqn_waiting_action=self.dqn_waiting_action,
                      next_decision_in_cycles=self.next_decision_in_cycles)
        result.update({f"front_row_max_{arm}": self.front_row_max[arm] for arm in ARMS})
        result.update(yellow_phase=self.yellow_phase or "",
                      entries_during_yellow=self.entries_during_yellow,
                      entries_during_red=self.entries_during_red,
                      jam_removed=self.jam_removed,
                      heavy_turns_rerouted=self.heavy_turns_rerouted,
                      uturns_rerouted=self.uturns_rerouted,
                      uturn_exit_counts=dict(self.uturn_exit_counts),
                      hard_brake_events=self.hard_brake_events,
                      guard_hard_stops=self.guard_hard_stops,
                      front_entries_on_red=self.front_entries_on_red,
                      permitted_right_on_red_entries=self.permitted_right_on_red_entries)
        return result

    def _phase_remaining(self):
        if self.train_mode:
            ticks = self.yellow_ticks_left if self.yellow_ticks_left > 0 else self.red_ticks_left
            if ticks > 0:
                return ticks * DT
            return max(0, self.next_decision_in_cycles) * DT
        if getattr(self, "signal_plan", "two_phase") == "split_hdt":
            (g_lvl, _, g_nw_l, g_se, y, ar,
             hdt_start, u_se_start, hdt_end, length) = self._split_layout()
            length_ticks = max(1, int(round(length / DT)))
            t = (max(0, self.cycle - 1) % length_ticks) * DT
            hdt_green_end = hdt_start + max(g_nw_l, u_se_start + g_se)
            if self.yellow_phase == "LVL":
                boundary = g_lvl + y
            elif self.yellow_phase == "HDT":
                boundary = hdt_start + hdt_end
            elif self.phase == "LVL":
                boundary = g_lvl
            elif self.phase == "HDT":
                boundary = hdt_green_end
            elif t < hdt_start:
                boundary = hdt_start
            else:
                boundary = length
            return max(0.0, boundary - t)
        t = max(0, self.cycle - 1) * DT
        length = self.green_lvl + self.green_hdt + 2 * self.all_red
        if length <= 0:
            return 0.0
        t %= length
        hdt_start = self.green_lvl + self.all_red
        if self.yellow_phase == "LVL":
            boundary = self.green_lvl
        elif self.yellow_phase == "HDT":
            boundary = hdt_start + self.green_hdt
        elif self.phase == "LVL":
            boundary = self.green_lvl - self._yellow
        elif self.phase == "HDT":
            boundary = hdt_start + self.green_hdt - self._yellow
        elif t < self.green_lvl:
            boundary = self.green_lvl
        elif t < hdt_start:
            boundary = hdt_start
        elif t < hdt_start + self.green_hdt:
            boundary = hdt_start + self.green_hdt
        else:
            boundary = length
        return max(0.0, boundary - t)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--cycles", type=int, default=4000)
    parser.add_argument("--sample-every", type=int, default=10)
    parser.add_argument("--flow-per-approach", type=float, default=2400)
    parser.add_argument("--motorbike-ratio", type=float, default=.85)
    parser.add_argument("--heavy-ratio", type=float, default=DEFAULT_HEAVY_RATIO,
                        help="share of heavy vehicles (trucks, buses) in random arrivals")
    parser.add_argument("--p-left", type=float, default=.2)
    parser.add_argument("--p-right", type=float, default=.2)
    parser.add_argument("--p-uturn", type=float, default=None,
                        help="share of U-turns (default 0.2/3 in safe mode, 0 in GAMA mode)")
    parser.add_argument("--uturn-exit-q-moto", type=float, default=0.5,
                        help="ratio q of the U-turn exit lane law for motorbikes (0: nearest exit)")
    parser.add_argument("--uturn-exit-q-car", type=float, default=0.5,
                        help="ratio q of the U-turn exit lane law for cars (0: nearest exit)")
    parser.add_argument("--green-lvl", type=float, default=FIXED_GREEN_LVL)
    parser.add_argument("--green-hdt", type=float, default=FIXED_GREEN_HDT)
    parser.add_argument("--all-red", type=float, default=FIXED_ALL_RED)
    parser.add_argument("--yellow", type=float, default=4.0,
                        help="yellow interval carved from the end of each green")
    parser.add_argument("--signal-plan", choices=("split_hdt", "two_phase"), default=None,
                        help="signal timing mode (default: split_hdt when green timings are omitted)")
    parser.add_argument("--demand-file", type=Path, default=None,
                        help="Replay demand CSV file (recommended for GAMA parity)")
    parser.add_argument("--mode", choices=("safe", "gama_2025_6_4"), default="safe",
                        help="safe simulation (default) or GAMA 2025.6.4 behavior profile")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.cycles < 0 or args.sample_every <= 0:
        parser.error("cycles must be non-negative and sample interval positive")
    if args.demand_file is None:
        sys.stderr.write("Warning: Running without --demand-file uses Python RNG for "
                         "vehicle generation; will not match GAMA replay demand.\n")
    sim = LeVanLuongSimulator(seed=args.seed,
        flow_per_approach=args.flow_per_approach,
        motorbike_ratio=args.motorbike_ratio, heavy_ratio=args.heavy_ratio,
        p_left=args.p_left, p_right=args.p_right, p_uturn=args.p_uturn,
        uturn_exit_q_moto=args.uturn_exit_q_moto, uturn_exit_q_car=args.uturn_exit_q_car,
        green_lvl=args.green_lvl, green_hdt=args.green_hdt, all_red=args.all_red,
        yellow=args.yellow, signal_plan=args.signal_plan,
        demand_file=args.demand_file, mode=args.mode)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=sim.snapshot().keys())
        writer.writeheader()
        writer.writerow(sim.snapshot())
        for _ in range(args.cycles):
            row = sim.step()
            if sim.cycle % args.sample_every == 0:
                writer.writerow(row)
    print(json.dumps(sim.snapshot(), ensure_ascii=False))


if __name__ == "__main__":
    if not __package__:
        sys.path.insert(0, str(ROOT.parent))
    from python_simulation.python_sim import main as run_cli
    run_cli()
elif __package__:
    from ._native import load_if_built
    load_if_built(__name__, __file__)
