#!/usr/bin/env python3
"""Local HTTP observer for the Le Van Luong Python traffic simulator.

By default it shows the observed scenario: the flows, vehicle and turning
shares and the signal plan counted in the video, under the parameter set of
``python-simulation/simulation/python_simulation/includes/calibration.json``.
Demand, simulator and counting lines come from
``python_simulation/field_scenario.py``. ``--synthetic`` (or ``--flow``) shows
equal synthetic flows on the four arms instead.
"""

import argparse
import json
import math
import sys
import tempfile
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
UI_DIR = ROOT / "python-simulation" / "ui"
GEOJSON_DIR = (ROOT / "python-simulation" / "simulation" / "python_simulation" / "includes")
sys.path.insert(0, str(ROOT))
PYTHON_SIM_ROOT = ROOT / "python-simulation" / "simulation"
sys.path.insert(0, str(PYTHON_SIM_ROOT))

from python_simulation import field_scenario
from python_simulation.demand import generate_demand
from python_simulation.python_sim import ARMS, DT, LeVanLuongSimulator
from python_simulation.sim_config import load_sim_config, saved_driving_behavior
from python_simulation.vehicle_geometry import SUBLANE_WIDTH

# Length of the demand schedule (steps): 27 min of synthetic traffic, 100 min
# of the observed scenario (its first 26 min are the run of field_check.py).
SYNTHETIC_HORIZON = 8000
OBSERVED_HORIZON = 30000


class RainbowController:
    """Greedy Rainbow DQN policy from a training run, acting on the observer's
    simulator exactly as ``train/logic/evaluate.py`` does in the Python env."""

    def __init__(self, weights):
        import torch
        from train.logic.gama_env import featurize
        from train.logic.lvl_env import ZoneTracker, _observation, observation_v5
        from train.logic.rainbow_agent import (ARCHITECTURE, ARCHITECTURE_V5,
                                               LEGACY_ARCHITECTURE,
                                               PREVIOUS_ARCHITECTURE, RainbowAgent)
        weights = Path(weights).resolve()
        checkpoint = torch.load(weights, map_location="cpu", weights_only=False)
        architecture = checkpoint.get("architecture")
        if architecture not in (ARCHITECTURE, ARCHITECTURE_V5,
                                LEGACY_ARCHITECTURE, PREVIOUS_ARCHITECTURE):
            raise ValueError(f"Not a Rainbow checkpoint: {architecture}")
        settings = dict(checkpoint.get("reward_settings", {}))
        r1_ref = settings.get("r1_ref", checkpoint.get("r1_ref", 50.0))
        settings.setdefault("r1_ref", r1_ref)
        config_path = weights.parent / "training_config.json"
        config = json.loads(config_path.read_text()) if config_path.exists() else {}
        self.queue_feature_scale = (settings.get("queue_feature_scale") or
                                    config.get("queue_feature_scale", "linear"))
        aux_size = (None if architecture == ARCHITECTURE_V5
                    else 17 if architecture == ARCHITECTURE else 13)
        self.agent = RainbowAgent(buffer_size=1, warmup=1, batch_size=1,
                                  atoms=checkpoint["atoms"], v_min=checkpoint["v_min"],
                                  v_max=checkpoint["v_max"], r1_ref=r1_ref,
                                  reward_mode=checkpoint["reward_mode"],
                                  reward_settings=settings, device="cpu",
                                  aux_size=aux_size)
        self.agent.load(str(weights))
        self.agent.eps = 0.0
        self.name = f"Rainbow DQN ({checkpoint['reward_mode'].upper()}) · {weights.parent.name}/{weights.name}"
        self._featurize, self._observation = featurize, _observation
        self._observation_v5, self._ZoneTracker = observation_v5, ZoneTracker
        self._zone_tracker = ZoneTracker()
        self.decisions = 0
        self.last_action = None

    def reset(self, sim=None):
        self.decisions = 0
        self.last_action = None
        self._zone_tracker = self._ZoneTracker()
        if sim is not None and self.agent.state_version == "v5":
            self._zone_tracker.update(sim)

    def observe(self, sim):
        # Same observation as LVLPythonEnv.read_state (train/logic/lvl_env.py).
        yellow_total = int(round(sim._yellow / DT))
        if self.agent.state_version == "v5":
            grid, aux = self._observation_v5(sim, self._zone_tracker)
            extra = {"spatial": grid, "aux_v5": aux,
                     "jam_removed": sim.jam_removed,
                     "hard_brake_events": sim.hard_brake_events}
            vehicles = []
        else:
            vehicles = []
            for vehicle in sim.vehicles:
                road, progress = sim._road_state(vehicle)
                remaining = max(0.0, sim.roads[road]["length"] - progress)
                vehicles.append((vehicle.speed, vehicle.desired, vehicle.lane,
                                 vehicle.occupied, road, remaining))
            extra = {"jam_removed": sim.jam_removed,
                     "hard_brake_events": sim.hard_brake_events}
        return self._observation(sim.cycle, sim.phase, sim.dqn_waiting_action,
                                 sim.next_decision_in_cycles, sim.created, sim.passed,
                                 sim.queue_time_integral, sim.system_time_integral,
                                 sim.weighted_delay_integral, vehicles, "spatial",
                                 green_cycles=getattr(sim, "green_ticks", None),
                                 mask=sim.action_mask(),
                                 transition_of=(sim.yellow_phase or sim._last_yellow),
                                 yellow_cycles=(yellow_total - sim.yellow_ticks_left
                                                if sim.yellow_phase else 0),
                                 extra=extra)

    def act(self, sim):
        state = self.observe(sim)
        action = self.agent.act(self._featurize(state, self.queue_feature_scale),
                                greedy=True, action_mask=state["action_mask"])
        sim.set_action(int(action))
        self.decisions += 1
        self.last_action = int(action)
        return action


class Observer:
    def __init__(self, seed=1, mode="fixed", junction_model=None,
                 sim_kwargs=None, flow=3000.0, controller=None,
                 observed_inputs=None, parameters=None, parameters_info=None):
        self.sim_kwargs = load_sim_config(config=sim_kwargs)
        # Observed scenario: ``parameters`` is the calibrated parameter set
        # (field_scenario.load_parameters), ``parameters_info`` its label.
        self.parameters = parameters
        self.parameters_info = parameters_info or {}
        self.counter = None
        configured_junction = self.sim_kwargs.pop("junction_model")
        self.junction_model = junction_model or configured_junction
        self.lock = threading.RLock()
        self.observed_inputs = observed_inputs
        if observed_inputs is not None:
            self.flow = float(sum(a["flow_veh_h"] for a in observed_inputs["arms"].values()) / len(ARMS))
        else:
            self.flow = float(flow)
        self.controller = controller
        self.seed = seed
        self._demand_path = None
        self.sim = None
        self.mode = "fixed"
        self.reset(seed, mode)

    def reset(self, seed, mode="fixed"):
        if mode not in ("fixed", "train"):
            raise ValueError("mode must be 'fixed' or 'train'")
        if self.controller is not None:
            mode = "train"  # the trained policy drives the signal
        if self._demand_path:
            self._demand_path.unlink(missing_ok=True)
        temp = tempfile.NamedTemporaryFile(prefix="lvl_observer_", suffix=".csv", delete=False)
        temp.close()
        self._demand_path = Path(temp.name)
        if self.observed_inputs is not None:
            field_scenario.write_demand(
                self._demand_path, seed, OBSERVED_HORIZON, self.observed_inputs,
                (self.parameters or {}).get("vehicle"),
                segments=field_scenario.run_segments(self.observed_inputs, OBSERVED_HORIZON))
        else:
            generate_demand(self._demand_path, seed=seed, horizon=SYNTHETIC_HORIZON,
                            flow_per_approach=self.flow,
                            heavy_ratio=self.sim_kwargs["heavy_ratio"],
                            p_uturn=self.sim_kwargs["p_uturn"])
        self.seed = seed
        self.mode = mode
        self._yaw = {}
        sim_kwargs = dict(self.sim_kwargs)
        if self.observed_inputs is not None:
            # The signal plan and the parameter set of the observed scenario
            # replace the defaults of the same names.
            sim_kwargs.update(self.observed_inputs["signal_plan"])
            sim_kwargs.update(field_scenario.simulator_kwargs(self.parameters))
        if mode == "train":
            sim_kwargs["signal_plan"] = "two_phase"
        self.sim = LeVanLuongSimulator(seed=seed, demand_file=self._demand_path,
                                       train_mode=(mode == "train"),
                                       junction_model=self.junction_model,
                                       **sim_kwargs)
        self.counter = (field_scenario.LineCounter(self.sim)
                        if self.observed_inputs is not None else None)
        if self.controller is not None:
            self.controller.reset(self.sim)
        self.auto_act()
        return self.state()

    def advance(self, cycles=1):
        """Step the simulator; the counting lines are read after every step."""
        if self.counter is None:
            self.sim.step(cycles)
            return
        for _ in range(cycles):
            self.sim.step(1)
            self.counter.update(self.sim)

    def field_state(self):
        """Observed scenario on the screen: source, parameter set and, by arm,
        the flow counted in the video against the flow counted at the same
        lines in this run since the start of the observation window."""
        inputs = self.observed_inputs
        first, last = field_scenario.window_ticks(inputs)
        now = min(self.sim.cycle, last)
        minutes = max(0.0, (now - first) * DT / 60.0)
        counts = self.counter.entered(first * DT, now * DT) if minutes > 0 else {}
        arms = {}
        for arm in ARMS:
            observed = inputs["arms"][arm]["flow_veh_h"]
            simulated = counts[arm] * 60.0 / minutes if minutes > 0 else None
            arms[arm] = {"observed_veh_h": round(observed),
                         "simulated_veh_h": None if simulated is None else round(simulated),
                         "error": None if simulated is None else round(simulated / observed - 1.0, 4)}
        return {"clock": field_scenario.clock_label(inputs), "hour": inputs.get("hour"),
                "window_min": round(field_scenario.window_minutes(inputs), 2),
                "elapsed_min": round(minutes, 2),
                "warmup_left_s": round(max(0.0, (first - self.sim.cycle) * DT), 1),
                "parameters": self.parameters_info, "arms": arms}

    def auto_act(self):
        if self.controller is not None and self.sim.dqn_waiting_action:
            self.controller.act(self.sim)

    def _body(self, vehicle):
        pose = (self.sim._rigid_pose(vehicle) if vehicle.wheelbase > 0 else
                vehicle.gap_path.pose(self.sim._geometry_roads[vehicle.road], vehicle.position))
        return [round(pose.x, 4), round(pose.y, 4), round(pose.tx, 6), round(pose.ty, 6)]

    def _route_body(self, vehicle):
        pose = self.sim._route_pose(vehicle, vehicle.position)
        return [round(pose.x, 4), round(pose.y, 4), round(pose.tx, 6), round(pose.ty, 6)]

    # Largest body yaw drawn relative to the path: motorcycles +-30 deg,
    # cars +-0.3 rad (the simulator's heading cone, MOTO_HEADING_SLOPE).
    YAW_LIMIT = {"motorbike": math.radians(30.0), "car": 0.3}

    def _update_yaw(self):
        """Body yaw relative to the path from the vehicle's actual motion.

        The simulator places cars and motorbikes tangent to their path; the
        observer turns the drawn body towards the direction it actually
        moved since the last snapshot (world displacement against the path
        tangent). A body that did not move keeps its yaw, so a vehicle
        standing half-way through a lane change stays angled. Before, the
        yaw came from the planned lane-change profile: a body whose sideways
        move was held was drawn angled while it went straight on, and below
        3 m/s a sideways move was drawn without any yaw.
        """
        sim = self.sim
        previous = getattr(self, "_yaw", {})
        current = {}
        for v in sim.vehicles:
            road, progress = sim._road_state(v)
            pose = sim._geometry_roads[road].pose(progress, v.current_lateral_shift)
            last = previous.get(v.creation_id)
            yaw = 0.0 if last is None else last[2]
            if last is not None:
                dx, dy = pose.x - last[0], pose.y - last[1]
                moved = math.hypot(dx, dy)
                if moved > 0.02:
                    forward = dx * pose.tx + dy * pose.ty
                    left = dx * -pose.ty + dy * pose.tx
                    yaw = math.atan2(left, max(forward, 0.0))
                    limit = self.YAW_LIMIT.get(v.kind, 0.3)
                    yaw = max(-limit, min(limit, yaw))
                elif v.lane_change_progress >= 1.0 and not v.dynamic_lateral:
                    yaw = 0.0
            current[v.creation_id] = (pose.x, pose.y, yaw)
        self._yaw = current
        return {vid: entry[2] for vid, entry in current.items()}

    def state(self):
        yaws = self._update_yaw()
        result = self.sim.snapshot()
        result["mode"] = self.mode
        result["junction_model"] = self.junction_model
        result["flow_per_approach"] = self.flow
        result["signal_plan"] = self.sim.signal_plan
        result["signals"] = self.sim.signal_snapshot()
        result["observed_demand"] = self.observed_inputs is not None
        if self.counter is not None:
            result["field"] = self.field_state()
        result["controller"] = (self.controller.name if self.controller is not None
                                else (f"fixed ({self.sim.signal_plan})" if self.mode == "fixed" else "manual"))
        if self.controller is not None:
            result["agent_decisions"] = self.controller.decisions
            result["agent_last_action"] = self.controller.last_action
        result["simulation_config"] = {"junction_model": self.junction_model,
                                       **self.sim_kwargs}
        vehicles = []
        for vehicle in self.sim.vehicles:
            road, progress = self.sim._road_state(vehicle)
            is_changing = bool(vehicle.lane_change_progress < 1.0)
            target_shift = getattr(vehicle, "target_lateral_shift", (vehicle.lane + (vehicle.occupied - 1) / 2.0) * SUBLANE_WIDTH)
            curr_shift = getattr(vehicle, "current_lateral_shift", target_shift)
            start_shift = getattr(vehicle, "start_lateral_shift", curr_shift)
            turn_signal = "none"
            if is_changing:
                if target_shift > start_shift + 0.05:
                    turn_signal = "left"
                elif target_shift < start_shift - 0.05:
                    turn_signal = "right"
            vehicles.append({
                "id": vehicle.demand_row_id,
                "road": road,
                "progress": round(progress, 4),
                "lane": vehicle.lane,
                "occupied": vehicle.occupied,
                "speed": round(vehicle.speed, 4),
                "speed_kmh": round(vehicle.speed * 3.6, 2),
                "is_car": vehicle.occupied > 1,
                "kind": vehicle.kind,
                "width": round(2 * vehicle.half_width, 2),
                # Body centre and heading in map coordinates, as the simulator
                # places it: rigid two-axle body (heavy vehicles), gap path, or
                # the vehicle's own sublane path. Drawing from road progress and
                # lateral shift put bodies up to 0.9 m off where a connector's
                # seam is offset (NW_SE: riders drawn into a U-turning car they
                # clear by 0.2 m, seed 6, 06/12/2026).
                "body": (self._body(vehicle) if vehicle.wheelbase > 0.0 or (vehicle.gap_path is not None and road == vehicle.gap_path.road)
                         else self._route_body(vehicle)),
                "wheelbase": round(vehicle.wheelbase, 2),
                "front_overhang": round(vehicle.front_overhang, 2),
                "arm": vehicle.arm,
                "to_arm": vehicle.to_arm,
                "turn": vehicle.maneuver,
                "length": round(vehicle.length, 2),
                "lateral_shift": round(curr_shift, 4),
                "start_lateral_shift": round(start_shift, 4),
                "target_lateral_shift": round(target_shift, 4),
                "lane_change_progress": round(getattr(vehicle, "lane_change_progress", 1.0), 4),
                "lateral_duration": round(getattr(vehicle, "lateral_duration", 0.8), 4),
                "is_changing_lane": is_changing,
                "yaw": round(yaws.get(vehicle.creation_id, 0.0), 4),
                "turn_signal": turn_signal,
            })
        result["vehicles"] = vehicles
        return result


def make_handler(observer):
    class Handler(BaseHTTPRequestHandler):
        def _json(self, data, status=200):
            body = json.dumps(data, separators=(",", ":")).encode()
            self.send_response(status)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def _body(self):
            try:
                length = int(self.headers.get("Content-Length", "0"))
            except ValueError:
                raise ValueError("Invalid Content-Length")
            if length <= 0 or length > 65536:
                raise ValueError("Request body must be between 1 and 65536 bytes")
            try:
                data = json.loads(self.rfile.read(length))
            except (json.JSONDecodeError, UnicodeDecodeError):
                raise ValueError("Body must be valid JSON")
            if not isinstance(data, dict):
                raise ValueError("JSON body must be an object")
            return data

        def do_GET(self):
            if self.path == "/":
                path = UI_DIR / "observer.html"
                try:
                    body = path.read_bytes()
                except OSError:
                    return self._json({"error": "observer.html not found"}, 404)
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return
            if self.path == "/api/roads":
                try:
                    body = (GEOJSON_DIR / "roads.geojson").read_bytes()
                except OSError:
                    return self._json({"error": "roads.geojson not found"}, 500)
                self.send_response(200)
                self.send_header("Content-Type", "application/geo+json; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return
            if self.path == "/api/areas":
                try:
                    body = (GEOJSON_DIR / "areas.geojson").read_bytes()
                except OSError:
                    return self._json({"error": "areas.geojson not found"}, 500)
                self.send_response(200)
                self.send_header("Content-Type", "application/geo+json; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return
            if self.path == "/api/state":
                with observer.lock:
                    return self._json(observer.state())
            return self._json({"error": "Not found"}, 404)

        def do_POST(self):
            try:
                data = self._body()
                if self.path == "/api/step":
                    cycles = data.get("cycles")
                    if type(cycles) is not int or not 1 <= cycles <= 100:
                        raise ValueError("cycles must be an integer from 1 to 100")
                    with observer.lock:
                        if observer.controller is not None:
                            for _ in range(cycles):
                                observer.auto_act()
                                observer.advance(1)
                            observer.auto_act()
                            result = observer.state()
                            result["step_status"] = "advanced"
                            result["cycles_advanced"] = cycles
                            return self._json(result)
                        if observer.mode == "train":
                            advanced = 0
                            while advanced < cycles and not observer.sim.dqn_waiting_action:
                                observer.advance(1)
                                advanced += 1
                            result = observer.state()
                            result["step_status"] = ("waiting_for_action"
                                if observer.sim.dqn_waiting_action else "advanced")
                            result["cycles_advanced"] = advanced
                            return self._json(result)
                        observer.advance(cycles)
                        result = observer.state()
                        result["step_status"] = "advanced"
                        result["cycles_advanced"] = cycles
                        return self._json(result)
                if self.path == "/api/action":
                    action = data.get("action")
                    if type(action) is not int or action not in (0, 2):
                        raise ValueError("action must be the integer 0 or 2")
                    with observer.lock:
                        if observer.controller is not None:
                            return self._json({"error": "The trained policy controls the signal"}, 409)
                        if observer.mode != "train":
                            return self._json({"error": "Actions are only available in train mode"}, 409)
                        if not observer.sim.dqn_waiting_action:
                            return self._json({"error": "Simulator is not waiting for a decision action"}, 409)
                        observer.sim.set_action(action)
                        return self._json(observer.state())
                if self.path == "/api/reset":
                    seed = data.get("seed")
                    if type(seed) is not int:
                        raise ValueError("seed must be an integer")
                    mode = data.get("mode", "fixed")
                    if mode not in ("fixed", "train"):
                        raise ValueError("mode must be 'fixed' or 'train'")
                    with observer.lock:
                        return self._json(observer.reset(seed, mode))
                return self._json({"error": "Not found"}, 404)
            except ValueError as exc:
                return self._json({"error": str(exc)}, 400)

        def log_message(self, fmt, *args):
            print("[%s] %s" % (self.log_date_time_string(), fmt % args), file=sys.stderr)

    return Handler


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--junction-model", choices=("negotiation", "reservation"),
                        default=None,
                        help="negotiation: vehicles enter, creep and weave (default); "
                             "reservation: the older ConflictEngine time-window arbiter")
    parser.add_argument("--startup-reaction", type=float, default=None,
                        help="max reaction delay (s) of a stopped queue at green onset")
    parser.add_argument("--startup-headway", type=float, default=None,
                        help="release headway (s) between queued vehicles in one sublane")
    parser.add_argument("--sim-config", type=Path,
                        help="Shared simulator JSON or calibrate_discharge output")
    parser.add_argument("--heavy-ratio", type=float, default=None,
                        help="share of heavy vehicles (trucks, buses) in the demand")
    parser.add_argument("--synthetic", action="store_true",
                        help="equal synthetic flows on the four arms and the simulator's "
                             "default parameters instead of the observed scenario")
    parser.add_argument("--flow", type=float, default=None,
                        help="synthetic demand per approach in vehicles/h (implies "
                             "--synthetic; default 3000)")
    parser.add_argument("--signal-plan", choices=("split_hdt", "two_phase"), default=None,
                        help="signal timing plan in fixed mode (default: split_hdt)")
    parser.add_argument("--yellow", type=float, default=None,
                        help="yellow interval (s) at each green-to-red transition")
    parser.add_argument("--observed", action="store_true",
                        help="observed scenario (the default unless --synthetic, --flow, "
                             "--sim-config or --weights is given)")
    parser.add_argument("--observed-inputs", type=Path, default=None,
                        help="observed_inputs.json of another data set (implies --observed)")
    parser.add_argument("--hour", type=int, default=None,
                        help="hour of video to show (default: the first one in the file)")
    parser.add_argument("--calibration", type=Path, default=None,
                        help="parameter set of the observed scenario "
                             "(default: python-simulation/simulation/python_simulation/includes/calibration.json)")
    parser.add_argument("--uncalibrated", action="store_true",
                        help="observed scenario with the simulator's default parameters")
    parser.add_argument("--weights", type=Path, default=None,
                        help="Rainbow DQN weights (.pt) of a training run: the greedy "
                             "policy drives the signal, e.g. "
                             "train/results/rainbow_r1_5m/best_weights.pt")
    args = parser.parse_args()
    controller = RainbowController(args.weights) if args.weights else None
    saved_sim_cfg = None
    if args.sim_config is None and args.weights is not None:
        weights_dir = Path(args.weights).resolve().parent
        summary_path = weights_dir / "training_summary.json"
        config_path = weights_dir / "training_config.json"
        if summary_path.exists():
            saved_sim_cfg = json.loads(summary_path.read_text()).get("training_config", {}).get("simulation_config")
        elif config_path.exists():
            saved_sim_cfg = json.loads(config_path.read_text()).get("simulation_config")
        if saved_sim_cfg is not None:
            saved_sim_cfg.setdefault("heavy_ratio", 0.0)
        saved_sim_cfg = saved_driving_behavior(saved_sim_cfg)
    simulation = load_sim_config(args.sim_config, config=saved_sim_cfg)
    if controller is not None and controller.agent.state_version == "v5":
        simulation.setdefault("observation_zone", 50.0)
    if args.junction_model:
        simulation["junction_model"] = args.junction_model
    if args.heavy_ratio is not None:
        simulation["heavy_ratio"] = args.heavy_ratio
    if args.signal_plan is not None:
        simulation["signal_plan"] = args.signal_plan
    if args.yellow is not None:
        simulation["yellow"] = args.yellow
    observed_inputs = parameters = parameters_info = None
    other_setup = (args.synthetic or args.flow is not None or args.sim_config is not None
                   or args.weights is not None)
    if (args.observed or args.observed_inputs is not None or args.calibration is not None
            or not other_setup):
        observed_inputs = field_scenario.load_inputs(args.observed_inputs, args.hour)
        if args.uncalibrated:
            parameters_info = {"file": "", "name": "mặc định (chưa hiệu chỉnh)", "status": ""}
        else:
            parameters, parameters_info = field_scenario.load_parameters(args.calibration)
    startup = dict(simulation.get("startup_params", {}))
    if args.startup_reaction is not None:
        startup["reaction_delay"] = args.startup_reaction
    if args.startup_headway is not None:
        startup["discharge_headway"] = args.startup_headway
    simulation["startup_params"] = startup
    junction_model = simulation.pop("junction_model")
    observer = Observer(args.seed, junction_model=junction_model,
                        sim_kwargs=simulation, flow=args.flow or 3000.0, controller=controller,
                        observed_inputs=observed_inputs, parameters=parameters,
                        parameters_info=parameters_info)
    print(f"Junction model: {junction_model}")
    if observed_inputs is not None:
        print(f"Demand: observed, {field_scenario.clock_label(observed_inputs)}, "
              f"mean {observer.flow:.0f} vehicles/h per approach")
        print(f"Parameters: {parameters_info['name']} [{parameters_info['file'] or 'defaults'}]"
              + (f" - {parameters_info['status']}" if parameters_info["status"] else ""))
    else:
        print(f"Demand: {observer.flow:.0f} vehicles/h per approach")
    print(f"Signal: {controller.name if controller else observer.sim.signal_plan}")
    server = ThreadingHTTPServer(("127.0.0.1", args.port), make_handler(observer))
    print(f"LVL observer listening at http://127.0.0.1:{args.port}/")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        if observer._demand_path:
            observer._demand_path.unlink(missing_ok=True)


if __name__ == "__main__":
    main()
