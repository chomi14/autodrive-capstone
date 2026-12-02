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
                                                             parallel_forward_right_s=.3, parallel_reverse_left_s=.3,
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

    def start_parallel_forward_right(self):
        self.start_turn()
        front = ParallelView(roadside=vertical(.35))
        for _ in range(self.core.p.parallel_turn_clear_frames - 1):
            assert self.tick(front).steering == 0
        command = self.tick(front)
        assert (self.core.state, command.steering, command.left_speed) == ('PARALLEL_FORWARD_RIGHT', 7, 70)
        return front


def test_acquired_roadside_exits_right_turn_in_same_tick_and_steers_for_x035():
    run = Run()
    run.start_turn()
    assert run.tick(previous_model=True).steering == 7  # Old model's x=.35 cannot trigger.
    assert run.tick(ParallelView()).steering == 7
    command = run.tick(ParallelView(roadside=vertical(.32)))
    assert run.core.state == 'PARALLEL_APPROACH'
    assert abs(run.core.errors['center'] + .03) < 1e-9
    assert (command.steering, command.left_speed) == (-4, 70)
    assert '통로선 검출' in run.core.transition
    assert run.tick(ParallelView(roadside=vertical(.35))).steering == 0
    assert run.tick(ParallelView(roadside=vertical(.39))).steering > 0


def test_turn_limit_ends_right_steer_even_with_no_roadside():
    run = Run()
    run.start_turn()
    for _ in range(9):
        assert run.tick(ParallelView()).steering == 7
    command = run.tick(ParallelView())
    assert run.core.state == 'PARALLEL_APPROACH'
    assert (command.steering, command.left_speed) == (0, 70)
    assert run.core.reason == 'PARALLEL_ROADSIDE_MISSING'


def test_parallel_turn_uses_fifteen_distinct_aligned_front_frames_without_vehicle():
    run = Run()
    run.start_turn()
    for _ in range(5):
        assert run.tick(ParallelView()).steering == 7
        assert run.core.state == 'TURN_RIGHT'
        assert run.core.parallel_turn_count == 0
    unaligned = ParallelView(roadside=Line(True, .48, 1.0, 1.3))
    rear = ParallelView(bays=(ParallelBay(2, .84, target_mask=True),))
    for _ in range(16):
        assert run.tick(unaligned, rear).left_speed == 70
        assert run.core.state == 'PARALLEL_APPROACH'
        assert run.core.parallel_turn_count == 0
    front = ParallelView(roadside=vertical(.35))
    for _ in range(14):
        assert run.tick(front).steering == 0
    stamp = run.now - 1
    same_frame = Observation(stamp, 'front', model='parallel', parallel=front)
    run.core.observe_front(same_frame, run.now)
    assert run.core.step(.05, run.now+50_000_000, True, front=same_frame).steering == 0
    assert run.core.parallel_turn_count == 14

    # A vehicle seen between timer ticks must also break the streak.
    vehicle = Observation(stamp+60_000_000, 'front', model='parallel',
                          parallel=replace(front, vehicle_found=True))
    run.core.observe_front(vehicle, vehicle.stamp_ns+1)
    assert run.core.parallel_turn_count == 0
    for _ in range(14):
        assert run.tick(front).steering == 0
    assert run.core.state == 'PARALLEL_APPROACH'
    command = run.tick(front, stale=('rear',))
    assert (run.core.state, command.steering, command.left_speed) == ('PARALLEL_FORWARD_RIGHT', 7, 70)


def test_parallel_turn_streak_resets_on_misalignment_or_stale_front():
    run = Run()
    run.start_turn()
    front = ParallelView(roadside=vertical(.35))
    for _ in range(4):
        run.tick(front)
    assert run.core.parallel_turn_count == 4
    run.tick(ParallelView(roadside=Line(True, .35, 1.0, 1.3)))
    assert run.core.parallel_turn_count == 0
    run.tick(front)
    assert run.core.parallel_turn_count == 1
    assert run.tick(front, stale=('front',)).left_speed == 0
    assert run.core.parallel_turn_count == 0
    run.tick(front)
    assert run.core.parallel_turn_count == 1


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
    for _ in range(2):
        assert run.tick(rear=close_far) == command
        assert run.core.state == 'PARALLEL_REVERSE_STRAIGHT'
    assert run.tick(rear=ParallelView()) == command
    assert run.core.state == 'PARALLEL_FAR_ALIGN'
    assert run.core.reason == 'PARALLEL_REVERSE_COMMAND_HELD'
    command = run.tick(rear=close_far)
    assert command.left_speed == -60 and command.steering > 0
    assert run.tick(rear=ParallelView()) == command
    assert run.core.reason == 'PARALLEL_REVERSE_COMMAND_HELD'
    assert run.tick(rear=replace(rear, depth=.62, yaw_error=-.1)).left_speed == -60
    assert run.core.reason == 'PARALLEL_FAR_LINE_LOST_USING_ROADSIDE'
    assert run.tick(rear=replace(rear, depth=.62, yaw_error=-.1, far_gap=.38, far_yaw_error=-.1)).left_speed == 0
    assert run.core.state == 'FINISHED'
    run.core.reset(run.now)
    assert run.core.model == 'perpendicular' and run.core.parallel_target == 0


def test_model_handoff_and_reverse_refuse_stale_frames():
    run = Run()
    run.start_turn()
    line = ParallelView(roadside=vertical(.35))
    assert run.tick(line, stale=('front',)).left_speed == 0
    assert run.core.state == 'TURN_RIGHT'
    assert run.tick(previous_model=True).left_speed == 0
    assert run.tick(line).left_speed == 70
    rear = ParallelView(roadside=vertical(.65), depth=-.15, yaw_error=0.0,
                        bays=(ParallelBay(0, .84, target_mask=True),))
    for _ in range(run.core.p.parallel_turn_clear_frames-1):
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
    assert run.tick(rear=replace(rear, far_gap=0.0, far_yaw_error=-.45)).left_speed == 0
    assert run.core.reason == 'PARALLEL_FAR_LINE_REACHED'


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
