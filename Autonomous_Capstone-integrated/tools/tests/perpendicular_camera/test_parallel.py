"""Parallel parking after the perpendicular exit: offline FSM, teach and geometry tests.

No models, ROS or cameras. Vehicle values are nearest-point rows in the
ORIGINAL image (0 top/far, 1 bottom/near), exactly as perception reports them.
"""
import copy
import math
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from skku_track_drive_pkg.modes.perpendicular_camera.configuration import load_config, validate_config
from skku_track_drive_pkg.modes.perpendicular_camera.core import CameraParkingCore, ControlConfig
from skku_track_drive_pkg.modes.perpendicular_camera.observations import Line, Observation, Vehicle
from skku_track_drive_pkg.modes.perpendicular_camera.parallel import nearest_vehicle, teach_values
from skku_track_drive_pkg.modes.perpendicular_camera.perception import extract

ROOT = Path(__file__).resolve().parents[3]
CONFIG = ROOT / 'src/vehicle_bringup_pkg/config/perpendicular_camera.yaml'
IDENTITY = [0.0, 1.0, 1.0, 1.0, 1.0, 0.0, 0.0, 0.0]
ALONG_ROW = Line(True, .25, 1.0, math.pi / 2)  # roadside line parallel to the car, on its left


def car(x=.5, y=.5, truncated=False):
    return Vehicle(x, y, truncated)


class PL:
    def __init__(self, **settings):
        values = dict(calibration_confirmed=True, parallel_enabled=True, stopped_hold_s=6.0)
        values.update(settings)
        self.ns = 1_000_000_000
        self.core = CameraParkingCore(ControlConfig(**values))
        self.core.step(.1, self.ns, True)  # W barrier

    def tick(self, front=None, rear=None, dt=.1):
        self.ns += int(dt * 1e9)
        obs = {role: None if values is None else Observation(self.ns - 1, role, **values)
               for role, values in (('front', front), ('rear', rear))}
        return self.core.step(dt, self.ns, True, **obs)

    def enter(self, state):
        self.core.enter(state, self.ns, 'test setup')

    def run(self, seconds, **kw):
        command = None
        for _ in range(round(seconds / .1)):
            command = self.tick(**kw)
        return command


# ---------------------------------------------------------------- config rules
def test_rule_hold_times_and_exit_are_enforced():
    with pytest.raises(ValueError, match='pl_hold_s'):
        ControlConfig(pl_hold_s=4.9)
    with pytest.raises(ValueError, match='stopped_hold_s >= 5'):
        ControlConfig(parallel_enabled=True)  # default perpendicular hold 3.0 s is below the rule
    with pytest.raises(ValueError, match='exit_enabled'):
        ControlConfig(parallel_enabled=True, stopped_hold_s=6.0, exit_enabled=False)
    with pytest.raises(ValueError, match='minimum-gap'):
        ControlConfig(pl_rear_stop_y=.96, pl_rear_min_y=.95)
    ControlConfig(parallel_enabled=True, stopped_hold_s=5.0)


def test_shipped_yaml_keeps_parallel_off_and_rule_hold_time():
    data = load_config(CONFIG)
    assert data['control']['parallel_enabled'] is False
    assert data['control']['stopped_hold_s'] >= 5.0
    assert data['front']['parallel_classes'] == {} and data['rear']['parallel_model_path'] == ''


def test_parallel_class_mapping_validation():
    data = load_config(CONFIG)
    data['front']['parallel_classes'] = {'vehicle': 'vehicle', 'parallel_roadside_line': 'parallel_roadside_line'}
    validate_config(data)
    bad = copy.deepcopy(data)
    bad['front']['parallel_classes'] = {'vehicle': 'out_line'}  # same model, same actual name twice
    with pytest.raises(ValueError, match='unique'):
        validate_config(bad)
    bad = copy.deepcopy(data)
    bad['front']['parallel_classes'] = {'obstacle': 'obstacle'}
    with pytest.raises(ValueError, match='may map only'):
        validate_config(bad)
    bad = copy.deepcopy(data)
    bad['rear']['parallel_model_path'] = '/tmp/parallel.pt'
    with pytest.raises(ValueError, match='needs parallel_classes'):
        validate_config(bad)


# ---------------------------------------------------------- perpendicular exit
@pytest.mark.parametrize('enabled,expected', [(True, 'PL_TURN'), (False, 'TURN_RIGHT')])
def test_escape_continues_into_parallel_only_when_enabled(enabled, expected):
    s = PL(parallel_enabled=enabled, escape_s=.3)
    s.enter('ESCAPE')
    s.run(.5, front={})
    assert s.core.state == expected


def test_turn_right_until_roadside_line_runs_along_the_car():
    s = PL()
    s.enter('PL_TURN')
    command = s.tick(front={})  # row line not longitudinal yet: keep turning
    assert (command.steering, command.left_speed) == (7, 60)
    s.tick(front={'roadside': ALONG_ROW})
    assert s.core.state == 'PL_APPROACH'


# ------------------------------------------------------------------- approach
def approach(**settings):
    s = PL(**settings)
    s.enter('PL_APPROACH')
    return s


@pytest.mark.parametrize('line_x,sign', [(.30, 1), (.20, -1)])
def test_approach_keeps_the_taught_side_gap(line_x, sign):
    s = approach()
    command = s.tick(front={'roadside': Line(True, line_x, 1.0, math.pi / 2)}, rear={})
    assert math.copysign(1, command.steering) == sign and command.left_speed == 60


def test_approach_waits_without_the_roadside_line():
    s = approach()
    command = s.tick(front={}, rear={})
    assert command.left_speed == 0 and s.core.reason == 'PL_ROADSIDE_MISSING'


def drive_past(s, x=.8):
    """One reference vehicle: beside the rear camera, then receding past pl_entry_y."""
    s.tick(front={'roadside': ALONG_ROW}, rear={'vehicles': (car(.97, .9, True),)})
    for y in (.75, .66, .60):
        s.tick(front={'roadside': ALONG_ROW}, rear={'vehicles': (car(x, y),)})


def test_entry_is_after_the_second_reference_vehicle():
    s = approach()
    drive_past(s)
    assert s.core.state == 'PL_APPROACH' and s.core.pl_passed == 1
    drive_past(s)
    assert s.core.state == 'PL_PAUSE'


def test_entry_index_one_when_first_vehicle_is_already_behind():
    s = approach(pl_entry_vehicle_index=1)
    drive_past(s)
    assert s.core.state == 'PL_PAUSE'


def test_vehicle_receding_far_from_entry_x_is_not_counted():
    s = approach(pl_entry_vehicle_index=1)
    drive_past(s, x=.3)
    assert s.core.state == 'PL_APPROACH' and s.core.pl_passed == 0


# --------------------------------------------------------------- reverse arcs
def test_left_then_right_reverse_arcs_stop_at_taught_rear_gap():
    s = PL(pl_arc_left_s=1.0)
    s.enter('PL_PAUSE')
    assert s.run(.6, rear={}).left_speed == 0
    s.run(.2, rear={})
    assert s.core.state == 'PL_ARC_LEFT'
    command = s.tick(rear={})
    assert (command.steering, command.left_speed) == (-7, -60)
    s.run(1.0, rear={})
    assert s.core.state == 'PL_ARC_RIGHT'
    command = s.tick(rear={'vehicles': (car(.5, .70),)})
    assert (command.steering, command.left_speed) == (7, -60)
    command = s.tick(rear={'vehicles': (car(.5, .86),)})
    assert command.left_speed == 0 and s.core.state == 'PL_ADJUST'


def test_right_arc_has_a_time_limit():
    s = PL(pl_arc_right_max_s=1.0)
    s.enter('PL_ARC_RIGHT')
    s.run(1.2, rear={})
    assert s.core.state == 'PL_ADJUST'


def test_rear_vehicle_inside_minimum_gap_stops_then_faults():
    s = PL()
    s.enter('PL_ARC_LEFT')
    command = s.tick(rear={'vehicles': (car(.5, .96),)})
    assert command.left_speed == 0 and s.core.reason == 'PL_REAR_TOO_CLOSE'
    s.run(5.0, rear={'vehicles': (car(.5, .96),)})
    assert s.core.state == 'FAULT_STOP'


def test_close_vehicle_outside_the_safety_band_does_not_stop():
    s = PL()
    s.enter('PL_ARC_LEFT')
    command = s.tick(rear={'vehicles': (car(.9, .96),)})
    assert command.left_speed == -60


def test_nearest_vehicle_ignores_truncated_and_out_of_band():
    vehicles = (car(.98, .99, True), car(.9, .9), car(.5, .7))
    assert nearest_vehicle(vehicles).y == .9
    assert nearest_vehicle(vehicles, .25, .75).y == .7


# ------------------------------------------------------------ center and hold
@pytest.mark.parametrize('front_y,rear_y,speed', [(.78, .83, 50), (.82, .80, -50)])
def test_adjust_moves_toward_the_balanced_position(front_y, rear_y, speed):
    s = PL()
    s.enter('PL_ADJUST')
    command = s.tick(front={'vehicles': (car(.5, front_y),)}, rear={'vehicles': (car(.5, rear_y),)})
    assert (command.steering, command.left_speed) == (0, speed)


def test_adjust_finishes_when_centered_and_holds_for_the_rule_time():
    s = PL()
    s.enter('PL_ADJUST')
    s.tick(front={'vehicles': (car(.5, .785),)}, rear={'vehicles': (car(.5, .80),)})
    assert s.core.state == 'PL_HOLD'
    assert s.run(5.9).left_speed == 0 and s.core.state == 'PL_HOLD'
    s.run(.2)
    assert s.core.state == 'PL_EXIT_RIGHT'


def test_adjust_with_only_the_rear_vehicle_and_timeout():
    s = PL(pl_adjust_timeout_s=1.0)
    s.enter('PL_ADJUST')
    command = s.tick(front={}, rear={'vehicles': (car(.5, .85),)})
    assert command.left_speed == 50
    s.run(1.0, front={}, rear={'vehicles': (car(.5, .85),)})
    assert s.core.state == 'PL_HOLD'


# ------------------------------------------------------------------ exit / OUT
def test_exit_right_left_then_out_line_finishes():
    s = PL(pl_exit_right_s=.3, pl_exit_left_s=.3)
    s.enter('PL_EXIT_RIGHT')
    assert s.tick(front={}).steering == 7
    s.run(.3, front={})
    assert s.core.state == 'PL_EXIT_LEFT'
    assert s.tick(front={}).steering == -7
    s.run(.3, front={})
    assert s.core.state == 'PL_TO_OUT'
    assert s.tick(front={}).left_speed == 60
    s.tick(front={'outline': Line(True, .5, .92, 0.0)})
    assert s.core.state == 'PL_OUT_OVERRUN'
    s.run(1.0, front={})
    assert s.core.state == 'FINISHED'


def test_missing_out_line_faults_after_the_limit():
    s = PL(pl_to_out_max_s=1.0)
    s.enter('PL_TO_OUT')
    s.run(1.2, front={})
    assert s.core.state == 'FAULT_STOP' and s.core.fault == 'PL_OUT_LINE_NOT_FOUND'


# ----------------------------------------------------------------------- teach
def status_obs(**overrides):
    base = {'valid': True, 'arrival_age_s': .05, 'vehicles': [], 'roadside': {'found': False, 'x': 0.0}}
    return {**base, **overrides}


def test_teach_reads_the_nearest_whole_vehicle_and_roadside_line():
    observations = {
        'front': status_obs(vehicles=[{'x': .5, 'y': .77, 'truncated': False}],
                            roadside={'found': True, 'x': .2468}),
        'rear': status_obs(vehicles=[{'x': .99, 'y': .99, 'truncated': True},
                                     {'x': .81, 'y': .63, 'truncated': False}]),
    }
    assert teach_values('entry', observations) == {'pl_entry_x': .81, 'pl_entry_y': .63}
    assert teach_values('center', observations) == {'pl_front_center_y': .77, 'pl_rear_center_y': .63}
    assert teach_values('lane', observations) == {'pl_line_target_x': .2468}


@pytest.mark.parametrize('observations,message', [
    ({}, '인식 결과가 없습니다'),
    ({'rear': status_obs(arrival_age_s=2.0)}, '지연'),
    ({'rear': status_obs(vehicles=[{'x': .99, 'y': .9, 'truncated': True}])}, '잘리지 않은'),
])
def test_teach_refuses_missing_stale_or_truncated_input(observations, message):
    with pytest.raises(ValueError, match=message):
        teach_values('rear_stop', observations)


# --------------------------------------------------- perception and transport
def parallel_cfg(role):
    result = copy.deepcopy(load_config(CONFIG)[role])
    result['persp_src'] = result['persp_dst'] = IDENTITY
    result['parallel_classes'] = {'vehicle': 'vehicle', 'parallel_roadside_line': 'parallel_roadside_line'}
    return result


def test_extract_reports_vehicle_nearest_points_and_roadside_line():
    w, h = 640, 480
    frame = np.full((h, w, 3), 40, np.uint8)
    whole = np.float32([[200, 100], [420, 100], [420, 300], [200, 300]])
    cut = np.float32([[0, 200], [120, 200], [120, 420], [0, 420]])
    line = np.float32([[150, 0], [166, 0], [166, h-1], [150, h-1]])
    obs, segmentation, _ = extract(frame, {'vehicle': [whole, cut], 'parallel_roadside_line': [line]},
                                   parallel_cfg('front'), 'front', 123)
    assert [v.truncated for v in obs.vehicles] == [True, False]  # sorted nearest first
    assert abs(obs.vehicles[1].y - 300/(h-1)) < .01
    assert obs.roadside.found and abs(obs.roadside.x - 158/w) < .02
    assert segmentation.shape == frame.shape


def test_extract_without_parallel_classes_is_unchanged():
    w, h = 640, 480
    obs, _, _ = extract(np.full((h, w, 3), 40, np.uint8), {}, load_config(CONFIG)['rear'] | {
        'persp_src': IDENTITY, 'persp_dst': IDENTITY}, 'rear', 123)
    assert obs.vehicles == () and not obs.roadside.found


def test_observation_json_round_trip_keeps_vehicles():
    obs = Observation(5, 'rear', vehicles=(car(.8, .6), car(.99, .9, True)), roadside=ALONG_ROW)
    assert Observation.from_json(obs.to_json()) == obs
    assert Observation.from_json(Observation(5, 'front').to_json()).vehicles == ()


def test_second_parallel_model_shares_live_confidence(monkeypatch, tmp_path):
    from skku_track_drive_pkg.modes.perpendicular_camera.model import ParkingModels
    calls = []

    def yolo(path, task):
        names = {0: 'parking_space', 1: 'end_line'} if path.endswith('main.pt') else {0: 'vehicle'}

        def predict(frame, device, conf, verbose):
            calls.append((Path(path).name, conf))
            return [SimpleNamespace(boxes=None, masks=None)]
        return SimpleNamespace(task='segment', names=names, predict=predict)
    monkeypatch.setitem(sys.modules, 'ultralytics', SimpleNamespace(YOLO=yolo))
    for name in ('main.pt', 'parallel.pt'):
        (tmp_path / name).write_bytes(b'test double')
    cfg = {'model_path': str(tmp_path / 'main.pt'), 'model_device': 'cpu', 'confidence': .5,
           'classes': {'parking_space': 'parking_space', 'end_line': 'end_line'},
           'parallel_classes': {'vehicle': 'vehicle'}, 'parallel_model_path': str(tmp_path / 'parallel.pt')}
    models = ParkingModels(cfg)
    cfg['confidence'] = .7  # live GUI tuning mutates the shared dictionary
    assert set(models.predict(None)) == {'parking_space', 'end_line', 'vehicle'}
    assert calls == [('main.pt', .7), ('parallel.pt', .7)]
