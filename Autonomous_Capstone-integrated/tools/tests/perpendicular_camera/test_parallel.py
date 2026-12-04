"""Camera-free tests for the integrated parallel parking phase."""
from dataclasses import replace
import math

import numpy as np
import pytest

from skku_track_drive_pkg.modes.perpendicular_camera.core import CameraParkingCore, ControlConfig
from skku_track_drive_pkg.modes.perpendicular_camera.observations import Line, Observation, ParallelBay, ParallelView
from skku_track_drive_pkg.modes.perpendicular_camera.parallel import extract_parallel


def vertical(x):
    return Line(True, x, 1.0, math.pi/2)


class Run:
    def __init__(self, config=None):
        self.core = CameraParkingCore(config or ControlConfig(escape_s=.3, direction_pause_s=.2, exit_turn_s=1.0,
                                                             parallel_roadside_reverse_s=.3, parallel_forward_right_s=.3,
                                                             parallel_reverse_left_s=.3,
                                                             parallel_reverse_straight_s=.3),
                                      require_calibration=False, parallel_enabled=True)
        self.now = 1_000_000_000
        self.core.enter('ESCAPE', self.now, 'parked')
        self.core.step(0, self.now, True)

    def tick(self, front=None, rear=None, *, previous_model=False, stale=(), armed=True):
        self.now += 100_000_000
        stamp = self.now-1
        if front is not None:
            front = Observation(stamp, 'front', model='parallel', parallel=front)
        elif previous_model:
            front = Observation(stamp, 'front', line=vertical(.35))
        if rear is not None:
            rear = Observation(stamp, 'rear', model='parallel', parallel=rear)
        return self.core.step(.1, self.now, armed, front, rear, stale_cameras=stale)

    def start_turn(self):
        for _ in range(3):
            command = self.tick(previous_model=True)
            assert (command.steering, command.left_speed) == (0, 200)
        command = self.tick(previous_model=True)
        assert (command.steering, command.left_speed) == (7, 110)
        assert self.core.state == 'TURN_RIGHT' and self.core.model == 'parallel'

    def finish_roadside_reverse(self):
        rear = ParallelView(roadside=vertical(self.core.p.parallel_rear_target_x))
        pause_ticks = math.ceil((self.core.p.direction_pause_s - 1e-9) / .1)
        reverse_ticks = math.ceil((self.core.p.parallel_roadside_reverse_s - 1e-9) / .1)
        assert self.core.state == 'PARALLEL_ROADSIDE_PAUSE_BEFORE_REVERSE'
        for _ in range(pause_ticks):
            assert self.tick(rear=rear).left_speed == 0
        assert self.core.state == 'PARALLEL_ROADSIDE_REVERSE'
        for _ in range(reverse_ticks):
            assert self.tick(rear=rear).left_speed == -60
        assert self.tick(rear=rear).left_speed == 0
        assert self.core.state == 'PARALLEL_ROADSIDE_PAUSE_BEFORE_FORWARD'
        for _ in range(pause_ticks):
            assert self.tick(rear=rear).left_speed == 0
        assert self.core.state == 'PARALLEL_SEEK_TURN'

    def start_forward_tracking(self):
        self.start_turn()
        front = ParallelView(roadside=vertical(self.core.p.parallel_target_x))
        rear = ParallelView(roadside=vertical(self.core.p.parallel_rear_target_x))
        assert self.tick(front, rear).left_speed == 0
        self.finish_roadside_reverse()
        return front

    def start_parallel_forward_right(self):
        front = self.start_forward_tracking()
        assert self.tick(replace(front, vehicle_found=True)).left_speed == 70
        for _ in range(self.core.p.parallel_turn_clear_frames - 1):
            assert self.tick(front).steering == 0
        command = self.tick(front)
        assert (self.core.state, command.steering, command.left_speed) == ('PARALLEL_FORWARD_RIGHT', 7, 70)
        return front


def test_roadside_detection_follows_front_line_until_rear_line_is_ready_for_reverse():
    run = Run(ControlConfig(escape_s=.3, direction_pause_s=.2, parallel_roadside_reverse_s=.3,
                            parallel_rear_target_x=.65, parallel_rear_position_gain=80.,
                            parallel_rear_angle_gain=5.))
    run.start_turn()
    assert run.tick(previous_model=True).steering == 7
    assert run.tick(ParallelView()).steering == 7
    front = ParallelView(roadside=Line(True, .32, 1.0, 1.3))
    rear = ParallelView(roadside=vertical(.69))
    command = run.tick(front, ParallelView())
    assert (command.steering, command.left_speed) == (-6, 70)
    assert run.core.state == 'PARALLEL_APPROACH_REAR_ROADSIDE'
    assert '통로선 검출' in run.core.transition
    assert run.tick(front, rear, stale=('rear',)).left_speed == 70
    assert run.core.reason == 'PARALLEL_WAIT_REAR_ROADSIDE'
    assert run.tick(ParallelView(), ParallelView()).left_speed == 0
    assert run.core.reason == 'PARALLEL_ROADSIDE_LOST'
    assert run.tick(ParallelView(), rear).left_speed == 0
    assert run.core.state == 'PARALLEL_ROADSIDE_PAUSE_BEFORE_REVERSE'
    for _ in range(2):
        assert run.tick(front, rear).left_speed == 0
    assert run.core.state == 'PARALLEL_ROADSIDE_REVERSE'
    command = run.tick(rear=rear)
    assert (command.steering, command.left_speed) == (-3, -60)
    angled = ParallelView(roadside=Line(True, .65, 1.0, math.pi/2+.2))
    assert run.tick(rear=angled).steering == -1
    assert run.tick(rear=rear).left_speed == -60
    assert run.tick(rear=rear).left_speed == 0
    assert run.core.state == 'PARALLEL_ROADSIDE_PAUSE_BEFORE_FORWARD'
    for _ in range(2):
        assert run.tick(front, rear).left_speed == 0
    assert run.core.state == 'PARALLEL_SEEK_TURN'
    command = run.tick(ParallelView(roadside=vertical(.39)), rear)
    assert (command.steering, command.left_speed) == (5, 70)


def test_turn_limit_ends_right_steer_and_late_roadside_detection_starts_timed_reverse():
    run = Run()
    run.start_turn()
    for _ in range(9):
        assert run.tick(ParallelView()).steering == 7
    command = run.tick(ParallelView())
    assert run.core.state == 'PARALLEL_APPROACH'
    assert (command.steering, command.left_speed) == (0, 70)
    assert run.core.reason == 'PARALLEL_ROADSIDE_MISSING'
    front = ParallelView(roadside=vertical(.35))
    assert run.tick(front).left_speed == 70
    assert run.core.state == 'PARALLEL_APPROACH_REAR_ROADSIDE'
    assert run.tick(front, ParallelView(roadside=vertical(.58))).left_speed == 0
    assert run.core.state == 'PARALLEL_ROADSIDE_PAUSE_BEFORE_REVERSE'


def test_parallel_turn_waits_for_detection_then_counts_distinct_front_frames():
    run = Run()
    front = run.start_forward_tracking()
    for _ in range(20):
        assert run.tick(front).left_speed == 70
        assert run.core.parallel_turn_count == 0
    assert run.tick(replace(front, vehicle_found=True)).left_speed == 70
    for _ in range(14):
        assert run.tick(front).steering == 0
    stamp = run.now - 1
    same_frame = Observation(stamp, 'front', model='parallel', parallel=front)
    assert run.core.step(.05, run.now+50_000_000, True, front=same_frame).steering == 0
    assert run.core.parallel_turn_count == 14

    # A detection between control ticks breaks the missed-frame streak.
    detected = Observation(stamp+60_000_000, 'front', model='parallel',
                           parallel=replace(front, vehicle_found=True))
    run.core.observe_front(detected, detected.stamp_ns+1)
    assert run.core.parallel_turn_count == 0
    for _ in range(14):
        assert run.tick(front).steering == 0
    assert run.core.state == 'PARALLEL_SEEK_TURN'
    command = run.tick(front, stale=('rear',))
    assert (run.core.state, command.steering, command.left_speed) == ('PARALLEL_FORWARD_RIGHT', 7, 70)


def test_forward_falls_back_to_rear_roadside_and_turns_on_front_vehicle_loss():
    run = Run(ControlConfig(escape_s=.3, parallel_turn_clear_frames=3,
                            parallel_rear_target_x=.65, parallel_rear_position_gain=80.,
                            parallel_rear_angle_gain=5.))
    front = run.start_forward_tracking()
    rear = ParallelView(roadside=vertical(.69))
    assert run.tick(replace(front, vehicle_found=True)).left_speed == 70
    command = run.tick(ParallelView(vehicle_found=True), rear)
    assert (command.steering, command.left_speed) == (-3, 70)
    assert run.core.reason == 'PARALLEL_FORWARD_USING_REAR_ROADSIDE'
    angled = ParallelView(roadside=Line(True, .65, 1.0, math.pi/2+.2))
    command = run.tick(ParallelView(), angled)
    assert (command.steering, command.left_speed) == (1, 70)
    assert run.core.parallel_turn_count == 1
    assert run.tick(ParallelView(), rear).left_speed == 70
    command = run.tick(ParallelView(), rear)
    assert (run.core.state, command.steering, command.left_speed) == ('PARALLEL_FORWARD_RIGHT', 7, 70)


def test_missing_roadside_stops_motion_and_stale_frames_break_the_turn_streak():
    run = Run(ControlConfig(escape_s=.3, parallel_turn_clear_frames=3))
    front = run.start_forward_tracking()
    assert run.tick(replace(front, vehicle_found=True)).left_speed == 70
    for _ in range(2):
        assert run.tick(front).left_speed == 70
    assert run.tick(front, stale=('front',)).left_speed == 0
    assert run.core.parallel_turn_count == 0

    for _ in range(2):
        assert run.tick(front).left_speed == 70
    assert run.tick(ParallelView(), ParallelView()).left_speed == 0
    assert run.core.state == 'PARALLEL_SEEK_TURN'
    assert run.core.reason == 'PARALLEL_ROADSIDE_LOST'
    assert run.core.parallel_turn_count == 0
    rear = ParallelView(roadside=vertical(.58))
    assert run.tick(ParallelView(), rear, stale=('rear',)).left_speed == 0
    assert run.tick(ParallelView(), rear).left_speed == 70
    assert run.core.parallel_turn_count == 1


def test_reverse_time_only_counts_motion_and_missing_rear_line_eventually_faults():
    run = Run(ControlConfig(escape_s=.3, direction_pause_s=.2, parallel_roadside_reverse_s=.3,
                            observation_loss_fault_s=.25))
    run.start_turn()
    front = ParallelView(roadside=vertical(.35))
    rear = ParallelView(roadside=vertical(.58))
    assert run.tick(front, rear).left_speed == 0
    for _ in range(2):
        assert run.tick(front, rear).left_speed == 0
    assert run.tick(rear=rear).left_speed == -60
    assert run.tick(rear=ParallelView()).left_speed == 0
    assert run.core.elapsed == pytest.approx(.1)
    assert run.tick(rear=rear, stale=('rear',)).left_speed == 0
    assert run.core.elapsed == pytest.approx(.1)
    assert run.tick(rear=rear).left_speed == -60
    assert run.tick(rear=rear).left_speed == -60
    assert run.tick(rear=rear).left_speed == 0
    assert run.core.state == 'PARALLEL_ROADSIDE_PAUSE_BEFORE_FORWARD'

    run = Run(ControlConfig(escape_s=.3, direction_pause_s=.2, observation_loss_fault_s=.25))
    run.start_turn()
    assert run.tick(front, rear).left_speed == 0
    for _ in range(5):
        assert run.tick(rear=ParallelView()).left_speed == 0
    assert run.core.state == 'FAULT_STOP'
    assert run.core.fault == 'OBSERVATION_LOSS_TIMEOUT: PARALLEL_REAR_ROADSIDE_MISSING'


def test_forward_tracking_times_out_when_no_vehicle_was_seen():
    run = Run(ControlConfig(escape_s=.3, exit_straight_s=.25))
    front = run.start_forward_tracking()
    for _ in range(3):
        assert run.tick(front).left_speed == 70
    assert run.tick(front).left_speed == 0
    assert run.core.fault == 'PARALLEL_APPROACH_LIMIT'


def test_parallel_hands_off_from_left_and_straight_reverse_to_far_line_control():
    run = Run()
    run.start_parallel_forward_right()
    rear = ParallelView(roadside=vertical(.65), depth=-.25, yaw_error=0.0,
                        bays=(ParallelBay(3, .84),))
    # Fresh imagery without a parking mask does not cancel the timed turn.
    for _ in range(2):
        command = run.tick(ParallelView())
        assert (command.steering, command.left_speed) == (7, 70)
    assert run.tick(ParallelView()).left_speed == 0
    assert run.core.state == 'PARALLEL_PAUSE'
    assert run.tick(rear=rear).left_speed == 0
    command = run.tick(rear=ParallelView())
    assert run.core.state == 'PARALLEL_REVERSE_LEFT'
    assert (command.steering, command.left_speed) == (-7, -60)
    # A detected line cannot skip the configured fixed reverse.
    close_far = replace(rear, far_gap=.74, far_yaw_error=-.45)
    assert run.tick(rear=close_far) == command
    assert run.tick(rear=ParallelView()) == command
    command = run.tick(rear=ParallelView())
    assert run.core.state == 'PARALLEL_REVERSE_STRAIGHT'
    assert (command.steering, command.left_speed) == (0, -60)
    close_vehicle = ParallelView(vehicle_found=True, vehicle_bottom_y=.998, vehicle_area_ratio=.35)
    for view in (close_far, close_vehicle):
        assert run.tick(rear=view) == command
        assert run.core.state == 'PARALLEL_REVERSE_STRAIGHT'
    assert run.tick(rear=ParallelView()) == command
    assert run.core.state == 'PARALLEL_FAR_ALIGN'
    assert run.core.reason == 'PARALLEL_REVERSE_COMMAND_HELD'
    command = run.tick(rear=close_far)
    assert command.left_speed == -60 and command.steering > 0
    assert run.tick(rear=ParallelView()) == command
    assert run.core.reason == 'PARALLEL_REVERSE_COMMAND_HELD'
    assert run.tick(rear=replace(rear, depth=.62, yaw_error=-.1)).left_speed == -60
    assert run.core.reason == 'PARALLEL_FAR_LINE_UNUSABLE_USING_ROADSIDE'
    command = run.tick(rear=replace(rear, depth=.62, yaw_error=-.1, far_gap=.38, far_yaw_error=-.1))
    assert command.left_speed == -60  # Line depth/angle alone cannot complete parking.
    assert run.tick(rear=ParallelView(far_gap=-.832, far_yaw_error=1.343)) == command
    assert run.tick(rear=replace(close_vehicle, vehicle_area_ratio=.03)) == command
    assert run.tick(rear=replace(close_vehicle, vehicle_bottom_y=.90)) == command
    assert run.tick(rear=close_vehicle).left_speed == 0
    assert run.core.state == 'PARALLEL_EXIT_HOLD'
    assert run.tick(rear=ParallelView()).left_speed == 0
    assert run.core.reason == 'PARALLEL_EXIT_HOLD: PARALLEL_PARKED'
    run.core.reset(run.now)
    assert run.core.model == 'perpendicular' and run.core.parallel_target == 0


@pytest.mark.parametrize('trigger,reason', [
    ('parked', 'PARALLEL_PARKED'),
    ('timeout', 'STATE_TIMEOUT: PARALLEL_FAR_ALIGN'),
    ('geometry_lost', 'OBSERVATION_LOSS_TIMEOUT: PARALLEL_REAR_GEOMETRY_MISSING'),
])
def test_parallel_exit_after_parking_or_reverse_fault(trigger, reason):
    run = Run(ControlConfig())
    core = run.core
    core.model = 'parallel'
    core.enter('PARALLEL_FAR_ALIGN', run.now, 'TEST')
    view = ParallelView()
    if trigger == 'parked':
        view = ParallelView(vehicle_found=True, vehicle_bottom_y=.998, vehicle_area_ratio=.35)
    elif trigger == 'timeout':
        core.elapsed = core.p.maneuver_timeout_s - .05
    else:
        core.loss_elapsed = core.p.observation_loss_fault_s - .05
    assert run.tick(rear=view).left_speed == 0
    assert core.state == 'PARALLEL_EXIT_HOLD'
    assert core.reason == f'PARALLEL_EXIT_HOLD: {reason}'
    assert not core.fault

    empty = ParallelView()
    for _ in range(49):
        assert run.tick().left_speed == 0
        assert core.state == 'PARALLEL_EXIT_HOLD'
    expected = (
        ('PARALLEL_EXIT_FIRST_RIGHT', 7, 110, 10),
        ('PARALLEL_EXIT_REVERSE_LEFT', -7, -110, 10),
        ('PARALLEL_EXIT_SECOND_RIGHT', 7, 110, 20),
        ('PARALLEL_EXIT_FORWARD_LEFT', -7, 110, 50),
        ('PARALLEL_EXIT_STRAIGHT', 0, 110, 100),
    )
    for state, steering, pwm, ticks in expected:
        for _ in range(ticks):
            command = run.tick(front=empty, rear=empty)
            assert (core.state, command.steering, command.left_speed, command.right_speed) == (
                state, steering, pwm, pwm)
    assert run.tick(front=empty).left_speed == 0
    assert core.state == 'FINISHED' and core.reason == 'PARALLEL_EXIT_COMPLETE'
    assert run.tick(front=empty).left_speed == 0


def test_parallel_exit_respects_disarm_tuning_and_camera_watchdog():
    run = Run(ControlConfig(parallel_exit_hold_s=.2, parallel_exit_first_right_s=.2,
                            parallel_exit_reverse_left_s=.3, parallel_exit_pwm=97,
                            observation_loss_fault_s=.25))
    core = run.core
    core.model = 'parallel'
    core.enter('PARALLEL_FAR_ALIGN', run.now, 'TEST')
    near = ParallelView(vehicle_found=True, vehicle_bottom_y=.998, vehicle_area_ratio=.35)
    empty = ParallelView()
    assert run.tick(rear=near).left_speed == 0
    for _ in range(10):
        assert run.tick(front=empty, rear=empty, armed=False).left_speed == 0
        assert core.state == 'PARALLEL_EXIT_HOLD' and core.elapsed == 0
    assert run.tick(front=empty).left_speed == 0
    assert run.tick(front=empty).left_speed == 97
    assert run.tick(front=empty).left_speed == 97
    assert run.tick(front=empty, rear=empty, stale=('rear',)).left_speed == 0
    assert core.reason == 'rear_INPUT_STALE'
    assert run.tick(front=empty, rear=empty).left_speed == -97
    for _ in range(3):
        assert run.tick(front=empty).left_speed == 0
    assert core.state == 'FAULT_STOP'
    assert core.fault == 'OBSERVATION_LOSS_TIMEOUT: rear_INPUT_MISSING'
    for _ in range(10):
        assert run.tick(front=empty, rear=empty).left_speed == 0
    assert core.state == 'FAULT_STOP'


def test_parallel_parking_camera_fault_does_not_start_exit():
    run = Run(ControlConfig(observation_loss_fault_s=.15))
    core = run.core
    core.model = 'parallel'
    core.enter('PARALLEL_FAR_ALIGN', run.now, 'TEST')
    assert run.tick().left_speed == 0
    assert run.tick().left_speed == 0
    assert core.state == 'FAULT_STOP'
    for _ in range(60):
        assert run.tick(front=ParallelView(), rear=ParallelView()).left_speed == 0
    assert core.state == 'FAULT_STOP'


def test_model_handoff_and_reverse_refuse_stale_frames():
    run = Run()
    run.start_turn()
    line = ParallelView(roadside=vertical(.35))
    assert run.tick(line, stale=('front',)).left_speed == 0
    assert run.core.state == 'TURN_RIGHT'
    assert run.tick(previous_model=True).left_speed == 0
    assert run.tick(line, ParallelView(roadside=vertical(.58))).left_speed == 0
    run.finish_roadside_reverse()
    assert run.tick(replace(line, vehicle_found=True)).left_speed == 70
    rear = ParallelView(roadside=vertical(.65), depth=-.15, yaw_error=0.0,
                        bays=(ParallelBay(0, .84, target_mask=True),))
    for _ in range(run.core.p.parallel_turn_clear_frames):
        assert run.tick(line).left_speed == 70
    assert run.core.state == 'PARALLEL_FORWARD_RIGHT'
    assert run.tick(line, rear, stale=('front',)).left_speed == 0
    assert run.core.elapsed == 0
    for _ in range(3):
        assert run.tick(line).left_speed == 70
    assert run.tick(line).left_speed == 0
    assert run.core.state == 'PARALLEL_PAUSE'
    assert run.tick(rear=rear, stale=('rear',)).left_speed == 0
    assert run.tick(rear=rear).left_speed == 0
    assert run.tick(rear=ParallelView()).left_speed == -60
    assert run.tick(rear=replace(rear, far_gap=0.0, far_yaw_error=-.45)).left_speed == -60
    assert run.core.reason == 'PARALLEL_TIMED_REVERSE_LEFT'


def test_parallel_default_maneuver_times_and_rear_control_handoff():
    run = Run(ControlConfig(escape_s=.3, exit_turn_s=1.0))
    line = run.start_parallel_forward_right()
    for _ in range(59):
        command = run.tick(line)
        assert (command.steering, command.left_speed) == (7, 70)
    assert run.tick(line).left_speed == 0
    assert run.core.state == 'PARALLEL_PAUSE'
    for _ in range(6):
        assert run.tick(rear=ParallelView()).left_speed == 0
    command = run.tick(rear=ParallelView())
    assert (command.steering, command.left_speed) == (-7, -60)
    for _ in range(29):
        assert run.tick(rear=ParallelView()) == command
    command = run.tick(rear=ParallelView())
    assert run.core.state == 'PARALLEL_REVERSE_STRAIGHT'
    assert (command.steering, command.left_speed) == (0, -60)
    far = ParallelView(far_gap=.85, far_yaw_error=-.45)
    for _ in range(29):
        assert run.tick(rear=far) == command
    command = run.tick(rear=far)
    assert (run.core.state, command.left_speed) == ('PARALLEL_FAR_ALIGN', -60)
    assert command.steering > 0


def rect(x0, y0, x1, y1):
    return np.float32([(x0, y0), (x1, y0), (x1, y1), (x0, y1)])


def geometry(polygons, role='rear', cfg=None):
    corners = [0., 1., 1., 1., 1., 0., 0., 0.]
    cfg = cfg or {'persp_src': corners, 'persp_dst': corners, 'min_longitudinal_span_ratio': .05}
    frame = np.zeros((480, 640, 3), np.uint8)
    obs, _, _ = extract_parallel(frame, polygons, cfg, ControlConfig(), role, 1)
    assert Observation.from_json(obs.to_json()) == obs
    return obs.parallel


def test_vehicle_visibility_uses_raw_frame_even_when_bev_clips_the_vehicle():
    cfg = {'persp_src': [.4, 1., .6, 1., .6, 0., .4, 0.],
           'persp_dst': [0., 1., 1., 1., 1., 0., 0., 0.],
           'min_longitudinal_span_ratio': .05}
    assert geometry({'vehicle': [rect(5, 30, 40, 90)]}, role='front', cfg=cfg).vehicle_found
    assert not geometry({}, role='front', cfg=cfg).vehicle_found


@pytest.mark.parametrize('occupied_y, expected', [(180, 2), (350, 3)])
def test_rear_geometry_indexes_from_row_end_without_seeing_bay_one(occupied_y, expected):
    view = geometry({
        'parallel_roadside_line': [rect(414, 25, 418, 465)],
        'parallel_far_line': [rect(555, 25, 559, 465)],
        'parallel_divider': [rect(416, 93, 557, 97), rect(416, 266, 557, 270)],
        'parallel_row_end': [rect(416, 439, 557, 443)],
        'parallel_parking_space': [rect(422, 99, 551, 264), rect(40, 99, 180, 264)],
        'vehicle': [rect(460, occupied_y-26, 510, occupied_y), rect(110, 320, 160, 350)],
    })
    assert view.route_target == expected
    assert view.roadside.x == pytest.approx(.65, abs=.01)
    assert [b.number for b in view.bays] == [3, 4]
    assert [b.number for b in view.bays if b.occupied] == [3 if expected == 2 else 4]
    assert [b.number for b in view.bays if b.target_mask] == [3]


def test_space_mask_can_fill_one_edge_and_wrong_row_mask_cannot_create_a_bay():
    view = geometry({
        'parallel_roadside_line': [rect(414, 25, 418, 465)],
        'parallel_divider': [rect(416, 390, 557, 394)],
        'parallel_parking_space': [rect(421, 220, 552, 388), rect(40, 220, 180, 388)],
    })
    assert len(view.bays) == 1 and view.bays[0].target_mask
    assert view.bays[0].entry_y == pytest.approx(.82, abs=.02)
    rear = geometry({'parallel_far_line': [rect(381, 25, 385, 465)]})
    assert rear.depth == pytest.approx(.55, abs=.02)
    assert rear.far_gap == pytest.approx(.45, abs=.02)


def test_rear_vehicle_area_and_bottom_are_measured_from_the_same_image_mask():
    polygons = {'vehicle': [rect(0, 100, 400, 400), rect(510, 425, 639, 479)]}
    rear = geometry(polygons)
    assert rear.vehicle_found
    assert rear.vehicle_bottom_y == pytest.approx(400/480)
    assert rear.vehicle_area_ratio == pytest.approx(400*300/(640*480))
    front = geometry(polygons, role='front')
    assert front.vehicle_found and front.vehicle_bottom_y is None
