import copy
import math
import pytest
from python_simulation.python_sim import LeVanLuongSimulator, DT, SUBLANE_WIDTH, turn_lane_bounds
from python_simulation.four_wheel_gap import make_path, DEFAULTS, profiles
from test_lane_change_followups_20261128 import _place


def scene(kind, **kwargs):
    sim = LeVanLuongSimulator(seed=1, flow_per_approach=0, gap_seek_car=True,
                              gap_seek_heavy=True, **kwargs)
    arm='SE'
    first,last=turn_lane_bounds(sim.roads[arm+'_in']['num_lanes'], sim._occupied[kind],'through')
    sim._create_vehicle(arm,'through',kind,first,30)
    v=sim.vehicles[-1]
    _place(v,sim._stop_position(v)-55,first, speed=1)
    v.time_since_lane_change=10
    # A narrow stopped leader on the outside edge leaves a viable escape.
    sim._create_vehicle(arm,'through','motorbike',first,30)
    other=sim.vehicles[-1]
    _place(other,v.position+(v.length+other.length)/2+(11 if kind=="car" else 15),first)
    other.desired=0.01
    return sim,v,other


@pytest.mark.parametrize('kind',['car','heavy'])
def test_path_no_sliding_and_heading_limit(kind):
    sim,v,_=scene(kind)
    p=DEFAULTS[kind]
    path=make_path(v,v.current_lateral_shift+SUBLANE_WIDTH,p)
    assert path.shift(v.position)==v.current_lateral_shift
    for i in range(101):
        x=v.position+i*path.distance/100
        assert abs(path.slope(x)) <= math.tan(p.angle)+1e-12
        assert abs(path.slope(x)*path.speed) <= p.lateral_speed+1e-12
    assert path.shift(v.position+path.distance)==pytest.approx(path.target)


@pytest.mark.parametrize('kind',['car','heavy'])
def test_real_queue_move(kind):
    sim,v,lead=scene(kind)
    start=v.current_lateral_shift
    for _ in range(120):
        sim.step(1)
    assert sim.four_wheel_gap.counts[(kind,'started')] >= 1, sim.four_wheel_gap.counts
    assert v.current_lateral_shift > start+0.5
    assert sim.jam_removed==0


def test_invalid_profile():
    for bad in ({'car':{'speed':False}}, {'heavy':{'angle':1}}, {'car':{'missing':1}}):
        with pytest.raises(ValueError): profiles(bad)


def test_car_on_heavy_off_and_old_configs_stay_off():
    # 30/11/2026: cars seek gaps by default, heavy vehicles stay opt-in.
    from python_simulation.sim_config import load_sim_config, saved_driving_behavior
    sim=LeVanLuongSimulator(flow_per_approach=0)
    assert sim.four_wheel_gap.enabled['car'] and not sim.four_wheel_gap.enabled['heavy']
    cfg=load_sim_config(config={})
    assert cfg['gap_seek_car'] and not cfg['gap_seek_heavy']
    old=saved_driving_behavior({})
    assert not old['gap_seek_car'] and not old['gap_seek_heavy'] and not old['heading_cone']
    sim=LeVanLuongSimulator(flow_per_approach=0,mode='gama_2025_6_4',gap_seek_car=True)
    assert not sim.four_wheel_gap.enabled['car']

@pytest.mark.parametrize('kind',['car','heavy'])
def test_move_completes_without_overlap(kind):
    from python_simulation.vehicle_geometry import polygons_overlap
    sim,v,lead=scene(kind)
    for _ in range(120):
        before_pos,before_shift=v.position,v.current_lateral_shift
        sim.step(1)
        if v.gap_path is not None:
            if abs(v.position-before_pos)<1e-10:
                assert v.current_lateral_shift == pytest.approx(before_shift)
            for other in sim.vehicles:
                if other is not v:
                    assert not any(polygons_overlap(a,b) for a in sim._body_polygons(v)
                                   for b in sim._body_polygons(other))
    assert sim.four_wheel_gap.counts[(kind,'completed')]>=1

@pytest.mark.parametrize('kind',['car','heavy'])
def test_close_standing_leader_cannot_be_slid_past(kind):
    sim,v,lead=scene(kind)
    _place(lead,v.position+(v.length+lead.length)/2+1,lead.lane)
    _place(v,v.position,v.lane,speed=0)
    before=v.current_lateral_shift
    for _ in range(20): sim.step(1)
    assert sim.four_wheel_gap.counts[(kind,'started')]==0
    assert v.current_lateral_shift==pytest.approx(before)


def test_geometry_rejects_occupied_target_and_no_stop_room():
    sim,v,lead=scene('car')
    # Call with no lane map to isolate geometric feasibility from IDM.
    path=sim.four_wheel_gap.candidate(sim,v,v.lane+1,None,55)
    assert path is not None
    state=(v.position,v.current_lateral_shift,v.rear_axle)
    assert sim.four_wheel_gap.candidate(sim,v,v.lane+1,None,2) is None
    sim._create_vehicle(v.arm,'through','car',v.lane+1,30)
    block=sim.vehicles[-1]
    _place(block,v.position+5,v.lane+1)
    assert sim.four_wheel_gap.candidate(sim,v,v.lane+1,None,55) is None
    assert (v.position,v.current_lateral_shift,v.rear_axle)==state


def test_checkpoint_during_manoeuvre():
    import pickle
    sim,v,_=scene('heavy')
    sim.step(5)
    assert v.gap_path is not None
    other=pickle.loads(pickle.dumps(sim))
    sim.step(15); other.step(15)
    assert [(v.position,v.current_lateral_shift) for v in sim.vehicles] == [
        (v.position,v.current_lateral_shift) for v in other.vehicles]


def test_follower_closing_fast_does_not_get_cut_off():
    sim,v,lead=scene('car')
    sim._create_vehicle(v.arm,'through','car',v.lane+1,30)
    follower=sim.vehicles[-1]
    _place(follower,v.position-8,v.lane+1,speed=12)
    sim.step(1)
    assert v.gap_path is None


def test_path_pose_tracks_heading_not_road_tangent():
    sim,v,_=scene('car')
    path=make_path(v,v.current_lateral_shift+SUBLANE_WIDTH,DEFAULTS['car'])
    v.gap_path=path
    v.position+=path.distance/2
    pose=path.pose(sim._geometry_roads[v.road],v.position)
    base=sim._geometry_roads[v.road].pose(v.position,path.shift(v.position))
    assert abs(pose.heading-base.heading)>0.01


def test_starting_heavy_path_does_not_teleport_front_axle():
    sim,v,_=scene('heavy')
    sim._commit_axles()
    before=sim._body_polygons(v)
    v.gap_path=make_path(v,v.current_lateral_shift+SUBLANE_WIDTH,DEFAULTS['heavy'])
    sim._axle_cache.clear()
    after=sim._body_polygons(v)
    for a,b in zip(before[0],after[0]):
        assert a==pytest.approx(b,abs=1e-9)

@pytest.mark.parametrize('kind',['car','heavy'])
def test_junction_rows_use_forward_path(kind):
    sim,v,lead=scene(kind,gap_seek_junction=True)
    _place(v,v.approach_end+20,1,speed=1)
    v.road=v.conn_road
    _place(lead,v.position+(v.length+lead.length)/2+(11 if kind=='car' else 15),1)
    lead.road=lead.conn_road
    v.rear_axle=None
    for _ in range(150):sim.step(1)
    assert sim.four_wheel_gap.counts[(kind,'junction_started')]==1
    assert sim.four_wheel_gap.counts[(kind,'completed')]>=1
    assert sim.jam_removed==0


def test_config_default_profiles_are_not_shared_mutably():
    from python_simulation.sim_config import load_sim_config
    a=load_sim_config(); b=load_sim_config()
    a['lateral_params']['car']={'speed':2}
    assert b['lateral_params']=={}
    assert load_sim_config()['lateral_params']=={}


def test_historical_worker_without_gap_engine_resumes_disabled():
    import pickle
    sim=LeVanLuongSimulator(seed=31,flow_per_approach=0)
    del sim.four_wheel_gap
    resumed=pickle.loads(pickle.dumps(sim))
    assert not any(resumed.four_wheel_gap.enabled.values())
    resumed.step(2)


def test_new_obstacle_pauses_path_and_release_allows_completion():
    sim,v,lead=scene('car')
    sim.step(5)
    assert v.gap_path is not None
    sim._create_vehicle(v.arm,'through','car',v.lane,30)
    obstacle=sim.vehicles[-1]
    _place(obstacle,v.position+9,v.lane)
    obstacle.desired=.01
    for _ in range(20):
        old_pos,old_shift=v.position,v.current_lateral_shift
        sim.step(1)
        if abs(v.position-old_pos)<1e-9:
            assert v.current_lateral_shift==pytest.approx(old_shift)
    assert v.lane_change_progress<1
    target=v.target_lateral_shift
    sim.vehicles.remove(obstacle)
    for _ in range(120):sim.step(1)
    # Completed along the path, or (blocked half-way, 01/12/2026) as an
    # ordinary lane change from where the body stood.
    assert v.lane_change_progress==1.0
    assert v.current_lateral_shift==pytest.approx(target)
    assert (sim.four_wheel_gap.counts[('car','completed')]==1 or
            sim.four_wheel_gap.counts[('car','execution_blocked')]>=1)


def test_blocked_path_does_not_freeze_the_vehicle():
    # A path blocked early (a standing body appears in the target band):
    # the car steers back to its own band and rolls on, instead of standing
    # behind the target band's body for good (01/12/2026 audit).
    sim,v,lead=scene('car')
    sim.step(5)
    assert v.gap_path is not None
    # A standing rider appears in the newly entered outer sublane of the target band.
    outer = v.lane + v.occupied - 1
    sim._create_vehicle(v.arm,'through','motorbike',outer,30)
    side=sim.vehicles[-1]
    _place(side,v.position+3.5,outer)
    side.desired=0.01
    start=v.position
    for _ in range(30): sim.step(1)
    counts=sim.four_wheel_gap.counts
    assert counts[('car','aborted')]+counts[('car','execution_blocked')]>=1
    assert v.position>start+1.0


def test_recorder_and_observer_export_actual_car_heading():
    import importlib.util
    from pathlib import Path
    from python_simulation.trajectory import TrajectoryRecorder
    sim,v,_=scene('car')
    sim.step(20)
    assert v.gap_path is not None
    expected=v.gap_path.pose(sim._geometry_roads[v.road],v.position)
    rec=TrajectoryRecorder(sim);rec.record();data=rec.arrays()
    index=list(data['vid']).index(v.creation_id)
    assert data['heading'][index]==pytest.approx(expected.heading)
    filename=Path(__file__).resolve().parents[2]/'scripts/lvl_observer_server.py'
    spec=importlib.util.spec_from_file_location('gap_observer_test',filename)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    obs=module.Observer.__new__(module.Observer);obs.sim=sim
    body=obs._body(v)
    assert body[2:]==pytest.approx([expected.tx,expected.ty],abs=1e-6)


def test_rejected_optional_paths_preserve_legacy_decisions():
    baseline=LeVanLuongSimulator(seed=1,gap_seek_car=False)
    enabled=LeVanLuongSimulator(seed=1,gap_seek_car=True,gap_seek_heavy=True,gap_seek_junction=True)
    enabled.four_wheel_gap.candidate=lambda *args:None
    baseline.step(300);enabled.step(300)
    assert baseline.snapshot()==enabled.snapshot()
    assert [(v.creation_id,v.position,v.speed,v.lane,v.current_lateral_shift) for v in baseline.vehicles]==[
        (v.creation_id,v.position,v.speed,v.lane,v.current_lateral_shift) for v in enabled.vehicles]
