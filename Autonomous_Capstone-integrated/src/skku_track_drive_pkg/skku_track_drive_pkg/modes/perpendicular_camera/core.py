"""Pure camera parking FSM, inspired by 4th SKKU motion_parking.py.

No camera, ROS or serial effects. PWM is not velocity; steering is a signed
discrete actuator request, positive RIGHT before the installation sign.
"""
from dataclasses import dataclass, fields
import math

from skku_track_drive_pkg.messages import MotionCommand
from .observations import axis_error
from .status import reason_text


PARALLEL_APPROACH_STATES = ('PARALLEL_APPROACH', 'PARALLEL_APPROACH_REAR_ROADSIDE', 'PARALLEL_SEEK_TURN')
PARALLEL_ROADSIDE_PAUSES = {
    'PARALLEL_ROADSIDE_PAUSE_BEFORE_REVERSE': 'PARALLEL_ROADSIDE_REVERSE',
    'PARALLEL_ROADSIDE_PAUSE_BEFORE_FORWARD': 'PARALLEL_SEEK_TURN',
}
PARALLEL_REVERSE_STATES = ('PARALLEL_PAUSE', 'PARALLEL_REVERSE_LEFT',
                           'PARALLEL_REVERSE_STRAIGHT', 'PARALLEL_FAR_ALIGN')
PARALLEL_TIMED_REVERSE_STATES = ('PARALLEL_REVERSE_LEFT', 'PARALLEL_REVERSE_STRAIGHT')
PARALLEL_EXIT_MANEUVER = {
    # Duration parameter, steering direction, drive direction, next state.
    'PARALLEL_EXIT_FIRST_RIGHT': ('parallel_exit_first_right_s', 1, 1, 'PARALLEL_EXIT_REVERSE_LEFT'),
    'PARALLEL_EXIT_REVERSE_LEFT': ('parallel_exit_reverse_left_s', -1, -1, 'PARALLEL_EXIT_SECOND_RIGHT'),
    'PARALLEL_EXIT_SECOND_RIGHT': ('parallel_exit_second_right_s', 1, 1, 'PARALLEL_EXIT_FORWARD_LEFT'),
    'PARALLEL_EXIT_FORWARD_LEFT': ('parallel_exit_forward_left_s', -1, 1, 'PARALLEL_EXIT_STRAIGHT'),
    'PARALLEL_EXIT_STRAIGHT': ('parallel_exit_straight_s', 0, 1, 'FINISHED'),
}


@dataclass(frozen=True)
class ControlConfig:
    calibration_confirmed: bool = False
    observation_timeout_s: float = 0.5
    observation_loss_fault_s: float = 5.0
    space_missing_frames: int = 5
    forward_pwm: int = 70
    reverse_pwm: int = 60
    escape_pwm: int = 200
    exit_pwm: int = 110
    max_steering: int = 7
    steering_sign: int = 1
    front_target_x: float = 0.7
    rear_target_x: float = 0.5
    front_position_gain: float = 135.0
    front_angle_gain: float = 8.771929824561404
    rear_position_gain: float = 14.0
    rear_angle_gain: float = 16.0
    end_angle_gain: float = 50.0
    steering_deadband: float = 0.3
    align_steering: int = -7
    align_fallback_s: float = 5.0
    front_limit_stop_y: float = 0.80
    direction_pause_s: float = 0.7
    reverse_right_s: float = 3.0
    end_steering_y: float = 1000 / 1280
    end_stop_y: float = 1250 / 1280
    stopped_hold_s: float = 3.0
    exit_enabled: bool = True
    escape_s: float = 1.5
    exit_turn_s: float = 10.0
    exit_straight_s: float = 20.0
    search_timeout_s: float = 60.0
    maneuver_timeout_s: float = 25.0
    parallel_forward_pwm: int = 70
    parallel_reverse_pwm: int = 60
    parallel_roadside_reverse_s: float = 6.0
    parallel_forward_right_s: float = 6.0
    parallel_reverse_left_s: float = 3.0
    parallel_reverse_straight_s: float = 3.0
    parallel_target_x: float = 0.35
    parallel_position_gain: float = 135.0
    parallel_angle_gain: float = 8.771929824561404
    parallel_rear_target_x: float = 0.58
    parallel_rear_position_gain: float = 135.0
    parallel_rear_angle_gain: float = 8.771929824561404
    parallel_turn_clear_frames: int = 15
    parallel_row_width_ratio: float = 0.22
    parallel_slot_length_ratio: float = 0.36
    parallel_rear_reference_y: float = 1.0
    parallel_stop_depth: float = 0.55
    parallel_vehicle_stop_bottom_y: float = 0.99
    parallel_vehicle_stop_area_ratio: float = 0.30
    parallel_far_position_gain: float = 8.0
    parallel_far_angle_gain: float = 24.0
    parallel_exit_pwm: int = 110
    parallel_exit_hold_s: float = 5.0
    parallel_exit_first_right_s: float = 1.0
    parallel_exit_reverse_left_s: float = 1.0
    parallel_exit_second_right_s: float = 2.0
    parallel_exit_forward_left_s: float = 5.0
    parallel_exit_straight_s: float = 10.0

    def __post_init__(self):
        # Exact types catch quoted booleans/integers and NaNs before arming.
        for item in fields(self):
            value = getattr(self, item.name)
            if type(value) is not type(item.default) or (type(value) in (int, float) and not math.isfinite(value)):
                raise ValueError(f'Invalid type/value for control.{item.name}')
        if not 1 <= self.space_missing_frames <= 100:
            raise ValueError('Space missing count must be in 1..100')
        if not 1 <= self.parallel_turn_clear_frames <= 100:
            raise ValueError('Parallel turn clear frame count must be in 1..100')
        if not (1 <= self.max_steering <= 7 and self.steering_sign in (-1, 1)):
            raise ValueError('Invalid confirmation or steering limits')
        if not all(1 <= pwm <= 255 for pwm in (self.forward_pwm, self.reverse_pwm,
                                               self.escape_pwm, self.exit_pwm, self.parallel_forward_pwm,
                                               self.parallel_reverse_pwm, self.parallel_exit_pwm)):
            raise ValueError('PWM must be in 1..255')
        if not -self.max_steering <= self.align_steering < 0:
            raise ValueError('align_steering must request a left turn within the output range')
        for name in ('front_target_x', 'rear_target_x', 'front_limit_stop_y',
                     'parallel_target_x', 'parallel_rear_target_x', 'parallel_rear_reference_y'):
            if not 0 <= getattr(self, name) <= 1:
                raise ValueError(f'{name} outside normalized image')
        for name in ('parallel_row_width_ratio', 'parallel_slot_length_ratio'):
            if not 0 < getattr(self, name) < .5:
                raise ValueError(f'{name} must be in (0, .5)')
        for name in ('parallel_stop_depth', 'parallel_vehicle_stop_bottom_y', 'parallel_vehicle_stop_area_ratio'):
            if not 0 < getattr(self, name) < 1:
                raise ValueError(f'{name} must be in (0, 1)')
        if min(self.parallel_position_gain, self.parallel_angle_gain,
               self.parallel_rear_position_gain, self.parallel_rear_angle_gain,
               self.parallel_far_position_gain, self.parallel_far_angle_gain) < 0:
            raise ValueError('Parallel steering gains must be nonnegative')
        if not 0 <= self.end_steering_y < self.end_stop_y <= 1:
            raise ValueError('Require 0 <= end_steering_y < end_stop_y <= 1')
        if self.steering_deadband < 0:
            raise ValueError('steering_deadband must be nonnegative')
        for item in fields(self):
            if item.name.endswith('_s') and getattr(self, item.name) <= 0:
                raise ValueError(f'{item.name} must be positive')
        if self.stopped_hold_s < self.direction_pause_s:
            raise ValueError('stopped_hold_s must cover reverse-to-forward stop')


class CameraParkingCore:
    def __init__(self, config=None, require_calibration=True, on_transition=None, parallel_enabled=False):
        self.p = config or ControlConfig()
        self.require_calibration = require_calibration
        self.on_transition = on_transition
        self.parallel_enabled = parallel_enabled
        self.state = 'SEARCHING_SPACE'
        self.transition = ''
        self.reset()

    def reset(self, now_ns=0, reason='RESET'):
        self.model = 'perpendicular'
        self.parallel_switch_ns = 0
        self.parallel_target = 0
        self.parallel_exit_hold_reason = ''
        self.enter('SEARCHING_SPACE', now_ns, reason)
        self.search_frame_stamp = 0
        self.was_armed = False
        self.fault = ''
        self.errors = {}

    def enter(self, state, now_ns, reason, *, observation_stamp_ns=None):
        previous = self.state
        self.state = state
        # Immediate transitions using the same camera may reuse the validated
        # source frame until a newer one arrives or the freshness budget expires.
        self.barrier_ns = now_ns if observation_stamp_ns is None else observation_stamp_ns - 1
        self.elapsed = self.loss_elapsed = 0.0
        self.missing_count = 0
        self.parallel_turn_count = 0
        self.parallel_frame_stamp = 0
        self.parallel_vehicle_seen = False
        self.last_reverse_command = None
        self.exit_command_active = False
        self.reason = reason
        if previous != state:
            self.transition = f'{previous} → {state} / {reason_text(reason)}'
            if self.on_transition is not None:
                self.on_transition(self.transition)

    def fail(self, reason, now_ns):
        if self.state in PARALLEL_REVERSE_STATES and reason in (
                f'STATE_TIMEOUT: {self.state}', 'OBSERVATION_LOSS_TIMEOUT: PARALLEL_REAR_GEOMETRY_MISSING'):
            return self._start_parallel_exit(now_ns, reason)
        self.fault = reason
        self.enter('FAULT_STOP', now_ns, reason)
        return MotionCommand()

    def _start_parallel_exit(self, now_ns, reason):
        self.parallel_exit_hold_reason = 'PARALLEL_EXIT_HOLD: ' + reason
        self.enter('PARALLEL_EXIT_HOLD', now_ns, self.parallel_exit_hold_reason)
        return MotionCommand()

    def command(self, steering=0.0, speed=0):
        # Round once, after continuous gains/deadband and physical saturation.
        p = self.p
        value = steering * p.steering_sign
        if abs(value) <= p.steering_deadband:
            value = 0.0
        value = max(-p.max_steering, min(p.max_steering, value))
        step = int(math.copysign(math.floor(abs(value) + .5), value))
        return MotionCommand(step, speed, speed)

    def _wait(self, reason, dt, now_ns):
        self.reason = reason
        self.parallel_turn_count = 0
        self.last_reverse_command = None
        self.exit_command_active = False
        # Maneuver elapsed freezes. A separate loss watchdog prevents a hidden
        # indefinite wait while the operator believes a maneuver is active.
        self.loss_elapsed += dt
        if self.loss_elapsed >= self.p.observation_loss_fault_s:
            return self.fail('OBSERVATION_LOSS_TIMEOUT: ' + reason, now_ns)
        return MotionCommand()

    def _observation_problem(self, camera, obs, now_ns, arrival_stale=False):
        if obs is None or obs.camera != camera:
            return camera + '_INPUT_MISSING'
        if arrival_stale or not 0 <= (now_ns - obs.stamp_ns) / 1e9 <= self.p.observation_timeout_s:
            return camera + '_INPUT_STALE'
        if not obs.valid:
            return camera + '_OBSERVATION_INVALID'
        if obs.stamp_ns <= self.barrier_ns:
            return camera + '_WAIT_FRESH'
        return ''

    def observe_front(self, obs, now_ns):
        # The adapter also calls this on reception so an intervening detection
        # cannot be overwritten by a newer frame before the control tick.
        if (self.state == 'SEARCHING_SPACE' and self.was_armed and obs.model == 'perpendicular'
                and self.missing_count < self.p.space_missing_frames
                and obs.stamp_ns > self.search_frame_stamp
                and not self._observation_problem('front', obs, now_ns)):
            self.search_frame_stamp = obs.stamp_ns
            self.missing_count = 0 if obs.space_found else self.missing_count + 1
        if (self.state not in PARALLEL_APPROACH_STATES or not self.was_armed
                or obs.stamp_ns <= self.parallel_frame_stamp):
            return
        if (self.parallel_frame_stamp
                and (obs.stamp_ns-self.parallel_frame_stamp)/1e9 > self.p.observation_timeout_s):
            self.parallel_turn_count = 0
        self.parallel_frame_stamp = obs.stamp_ns
        if obs.model != 'parallel' or self._observation_problem('front', obs, now_ns):
            self.parallel_turn_count = 0
            return
        front = obs.parallel
        # Slot numbers are displayed for diagnosis. The turn trigger uses
        # vehicle detections from the front camera's raw frame.
        if front.route_target in (2, 3) and not self.parallel_target:
            self.parallel_target = front.route_target
        if self.state != 'PARALLEL_SEEK_TURN':
            return
        if front.vehicle_found:
            self.parallel_vehicle_seen = True
            self.parallel_turn_count = 0
        elif self.parallel_vehicle_seen:
            self.parallel_turn_count = min(self.parallel_turn_count+1, self.p.parallel_turn_clear_frames)

    def _reverse_along_roadside(self, obs, dt, now_ns):
        p = self.p
        if self.exit_command_active:
            self.elapsed += dt
        if self.elapsed + 1e-9 >= p.parallel_roadside_reverse_s:
            self.enter('PARALLEL_ROADSIDE_PAUSE_BEFORE_FORWARD', now_ns, 'PARALLEL_ROADSIDE_REVERSE_COMPLETE')
            return MotionCommand()
        road = obs.parallel.roadside
        if not road.found:
            return self._wait('PARALLEL_REAR_ROADSIDE_MISSING', dt, now_ns)
        error, yaw = road.x-p.parallel_rear_target_x, axis_error(road.yaw)
        self.errors = {'rear_center': error, 'rear_yaw': yaw}
        self.reason = 'PARALLEL_ROADSIDE_REVERSE'
        self.loss_elapsed = 0.0
        self.exit_command_active = True
        return self.command(-(p.parallel_rear_position_gain*error + p.parallel_rear_angle_gain*yaw),
                            -p.parallel_reverse_pwm)

    def _approach_parallel(self, obs, rear, dt, now_ns, stale_cameras):
        p = self.p
        if self.exit_command_active:
            self.elapsed += dt
        if self.elapsed >= p.exit_straight_s:
            return self.fail('PARALLEL_APPROACH_LIMIT', now_ns)
        front = obs.parallel
        road = front.roadside
        if self.state == 'PARALLEL_APPROACH' and road.found:
            elapsed = self.elapsed
            self.enter('PARALLEL_APPROACH_REAR_ROADSIDE', now_ns, 'PARALLEL_ROADSIDE_ACQUIRED',
                       observation_stamp_ns=obs.stamp_ns)
            self.elapsed = elapsed
        self.observe_front(obs, now_ns)
        if self.state == 'PARALLEL_APPROACH_REAR_ROADSIDE':
            rear_problem = self._observation_problem('rear', rear, now_ns, 'rear' in stale_cameras)
            if not rear_problem and rear.model == self.model and rear.parallel.roadside.found:
                self.enter('PARALLEL_ROADSIDE_PAUSE_BEFORE_REVERSE', now_ns, 'PARALLEL_REAR_ROADSIDE_ACQUIRED')
                return MotionCommand()
            if not road.found:
                return self._wait('PARALLEL_ROADSIDE_LOST', dt, now_ns)
        steering = 0.0
        if road.found:
            error, yaw = road.x-p.parallel_target_x, axis_error(road.yaw)
            self.errors = {'center': error, 'yaw': yaw}
            steering = p.parallel_position_gain*error + p.parallel_angle_gain*yaw
            if self.state == 'PARALLEL_APPROACH_REAR_ROADSIDE':
                self.reason = 'PARALLEL_WAIT_REAR_ROADSIDE'
            elif front.vehicle_found:
                self.reason = 'PARALLEL_FRONT_VEHICLE_FOUND'
            else:
                self.reason = 'PARALLEL_FRONT_CLEAR' if self.parallel_vehicle_seen else 'PARALLEL_WAIT_VEHICLE'
        elif self.state == 'PARALLEL_SEEK_TURN':
            problem = self._observation_problem('rear', rear, now_ns, 'rear' in stale_cameras)
            if problem:
                return self._wait(problem, dt, now_ns)
            if rear.model != self.model:
                return self._wait('PARKING_MODEL_WAIT_FRESH', dt, now_ns)
            rear_road = rear.parallel.roadside
            if not rear_road.found:
                return self._wait('PARALLEL_ROADSIDE_LOST', dt, now_ns)
            error, yaw = rear_road.x-p.parallel_rear_target_x, axis_error(rear_road.yaw)
            self.errors = {'rear_center': error, 'rear_yaw': yaw}
            # The rear view mirrors the lateral error. Forward travel changes
            # the heading correction's sign from the reverse controller.
            steering = -p.parallel_rear_position_gain*error + p.parallel_rear_angle_gain*yaw
            self.reason = 'PARALLEL_FORWARD_USING_REAR_ROADSIDE'
        else:
            self.reason = 'PARALLEL_ROADSIDE_MISSING'
        if self.parallel_turn_count >= p.parallel_turn_clear_frames:
            reason = f'PARALLEL_FRONT_CLEAR_COMPLETE: {p.parallel_turn_clear_frames}'
            self.enter('PARALLEL_FORWARD_RIGHT', now_ns, reason,
                       observation_stamp_ns=obs.stamp_ns)
            self.exit_command_active = True
            return self.command(p.max_steering, p.parallel_forward_pwm)
        self.loss_elapsed = 0.0
        self.exit_command_active = True
        return self.command(steering, p.parallel_forward_pwm)

    def _reverse_parallel(self, obs, dt, now_ns):
        p = self.p
        view = obs.parallel
        self.reason = 'ACTIVE'
        if self.state not in PARALLEL_TIMED_REVERSE_STATES or self.last_reverse_command is not None:
            self.elapsed += dt
        use_far = view.far_gap is not None and view.far_gap > 0
        if use_far:
            depth, yaw = 1-view.far_gap, view.far_yaw_error
        elif view.far_gap is None or view.roadside.found:
            depth, yaw = view.depth, view.yaw_error
        else:
            # A nonpositive gap gives no usable distance for approaching the line.
            depth, yaw = None, None
        self.errors = {'depth': depth, 'yaw': yaw}
        if self.state == 'PARALLEL_PAUSE':
            if self.elapsed + 1e-9 < p.direction_pause_s:
                self.reason = 'DIRECTION_PAUSE'
                return MotionCommand()
            self.enter('PARALLEL_REVERSE_LEFT', now_ns, 'DIRECTION_PAUSE_COMPLETE',
                       observation_stamp_ns=obs.stamp_ns)
        if self.elapsed >= p.maneuver_timeout_s:
            return self.fail('STATE_TIMEOUT: ' + self.state, now_ns)
        if self.state == 'PARALLEL_REVERSE_LEFT' and self.elapsed + 1e-9 < p.parallel_reverse_left_s:
            self.reason = 'PARALLEL_TIMED_REVERSE_LEFT'
            self.loss_elapsed = 0.0
            self.last_reverse_command = self.command(-p.max_steering, -p.parallel_reverse_pwm)
            return self.last_reverse_command

        if self.state == 'PARALLEL_REVERSE_LEFT':
            self.enter('PARALLEL_REVERSE_STRAIGHT', now_ns, 'PARALLEL_TIMED_REVERSE_LEFT_COMPLETE',
                       observation_stamp_ns=obs.stamp_ns)
        if self.state == 'PARALLEL_REVERSE_STRAIGHT':
            if self.elapsed + 1e-9 < p.parallel_reverse_straight_s:
                self.reason = 'PARALLEL_TIMED_REVERSE_STRAIGHT'
                self.loss_elapsed = 0.0
                self.last_reverse_command = self.command(speed=-p.parallel_reverse_pwm)
                return self.last_reverse_command
            last_command = self.last_reverse_command
            self.enter('PARALLEL_FAR_ALIGN', now_ns, 'PARALLEL_TIMED_REVERSE_STRAIGHT_COMPLETE',
                       observation_stamp_ns=obs.stamp_ns)
            self.last_reverse_command = last_command
        if (view.vehicle_bottom_y is not None and view.vehicle_bottom_y >= p.parallel_vehicle_stop_bottom_y
                and view.vehicle_area_ratio >= p.parallel_vehicle_stop_area_ratio):
            return self._start_parallel_exit(now_ns, 'PARALLEL_PARKED')
        if depth is None or yaw is None:
            if self.last_reverse_command is not None:
                self.reason = 'PARALLEL_REVERSE_COMMAND_HELD'
                return self.last_reverse_command
            self.elapsed -= dt
            return self._wait('PARALLEL_REAR_GEOMETRY_MISSING', dt, now_ns)
        self.loss_elapsed = 0.0
        if not use_far:
            self.reason = 'PARALLEL_FAR_LINE_UNUSABLE_USING_ROADSIDE'
        # A left turn while backing yaws the body away from the parking row.
        # The rear BEV then has negative angle error, so -gain*yaw unwinds right.
        steer = p.parallel_far_position_gain*(depth-p.parallel_stop_depth) - p.parallel_far_angle_gain*yaw
        self.last_reverse_command = self.command(steer, -p.parallel_reverse_pwm)
        return self.last_reverse_command

    def _parallel_exit(self, dt, now_ns, front, rear, stale_cameras):
        p = self.p
        state = self.state
        if state == 'PARALLEL_EXIT_HOLD':
            self.elapsed += dt
            if self.elapsed + 1e-9 < p.parallel_exit_hold_s:
                self.reason = self.parallel_exit_hold_reason
                return MotionCommand()
            next_state = 'PARALLEL_EXIT_FIRST_RIGHT'
        else:
            duration, _, _, following = PARALLEL_EXIT_MANEUVER[state]
            if self.exit_command_active:
                self.elapsed += dt
            next_state = following if self.elapsed + 1e-9 >= getattr(p, duration) else state

        if next_state == 'FINISHED':
            self.enter('FINISHED', now_ns, 'PARALLEL_EXIT_COMPLETE')
            return MotionCommand()

        _, steering, direction, _ = PARALLEL_EXIT_MANEUVER[next_state]
        camera, obs = ('rear', rear) if direction < 0 else ('front', front)
        problem = self._observation_problem(camera, obs, now_ns, camera in stale_cameras)
        if problem:
            return self._wait(problem, dt, now_ns)
        if obs.model != self.model:
            return self._wait('PARKING_MODEL_WAIT_FRESH', dt, now_ns)
        if next_state != state:
            self.enter(next_state, now_ns, next_state, observation_stamp_ns=obs.stamp_ns)
        self.loss_elapsed = 0.0
        self.reason = next_state
        self.exit_command_active = True
        return self.command(steering*p.max_steering, direction*p.parallel_exit_pwm)

    def step(self, dt, now_ns, armed, front=None, rear=None, *, stale_cameras=()):
        p = self.p
        self.errors = {}
        dt = max(0.0, min(float(dt), .2))
        if not armed:
            self.was_armed = False
            self.missing_count = 0
            self.parallel_turn_count = 0
            self.reason = 'DISARMED'
            return MotionCommand()
        if not self.was_armed:
            # A W/resume must wait for captures made AFTER W, including after S.
            self.barrier_ns = max(self.barrier_ns, now_ns)
            self.missing_count = 0
            self.parallel_turn_count = 0
            self.parallel_vehicle_seen = False
            self.last_reverse_command = None
            self.exit_command_active = False
            self.was_armed = True
        if self.state in ('FAULT_STOP', 'FINISHED'):
            self.reason = self.fault or ('PARALLEL_EXIT_COMPLETE' if self.model == 'parallel' else 'FINISHED')
            return MotionCommand()
        if self.require_calibration and not p.calibration_confirmed:
            self.reason = 'CALIBRATION_NOT_CONFIRMED'
            return MotionCommand()

        if self.state == 'PARALLEL_EXIT_HOLD' or self.state in PARALLEL_EXIT_MANEUVER:
            return self._parallel_exit(dt, now_ns, front, rear, stale_cameras)

        if self.state == 'STOPPED':
            self.reason = 'PARKED'
            self.elapsed += dt
            if p.exit_enabled and self.elapsed >= p.stopped_hold_s:
                self.enter('ESCAPE', now_ns, 'PARKED_HOLD_COMPLETE')
            return MotionCommand()

        if self.state in PARALLEL_ROADSIDE_PAUSES:
            self.elapsed += dt
            self.reason = self.state
            if self.elapsed + 1e-9 >= p.direction_pause_s:
                next_state = PARALLEL_ROADSIDE_PAUSES[self.state]
                self.enter(next_state, now_ns, next_state)
            return MotionCommand()

        camera = ('rear' if self.state in ('DIRECTION_PAUSE', 'REVERSE_RIGHT', 'PARKING_IN',
                                           'PARALLEL_ROADSIDE_REVERSE', *PARALLEL_REVERSE_STATES) else 'front')
        obs = rear if camera == 'rear' else front
        problem = self._observation_problem(camera, obs, now_ns, camera in stale_cameras)
        if problem:
            return self._wait(problem, dt, now_ns)
        if obs.model != self.model:
            if (self.state == 'TURN_RIGHT' and self.model == 'parallel' and self.exit_command_active
                    and self.elapsed + dt + 1e-9 < p.exit_turn_s
                    and (now_ns - self.parallel_switch_ns)/1e9 <= p.observation_timeout_s):
                self.reason = 'PARALLEL_MODEL_SWITCH'
                self.elapsed += dt
                return self.command(p.max_steering, p.exit_pwm)
            return self._wait('PARKING_MODEL_WAIT_FRESH', dt, now_ns)

        if self.state in PARALLEL_REVERSE_STATES:
            return self._reverse_parallel(obs, dt, now_ns)
        if self.state == 'PARALLEL_ROADSIDE_REVERSE':
            return self._reverse_along_roadside(obs, dt, now_ns)
        if self.state == 'PARALLEL_FORWARD_RIGHT':
            if self.exit_command_active:
                self.elapsed += dt
            if self.elapsed + 1e-9 >= p.parallel_forward_right_s:
                self.enter('PARALLEL_PAUSE', now_ns, 'PARALLEL_TIMED_FORWARD_COMPLETE')
                return MotionCommand()
            self.reason = 'PARALLEL_TIMED_FORWARD_RIGHT'
            self.loss_elapsed = 0.0
            self.exit_command_active = True
            return self.command(p.max_steering, p.parallel_forward_pwm)
        if self.state in PARALLEL_APPROACH_STATES:
            return self._approach_parallel(obs, rear, dt, now_ns, stale_cameras)

        # Count intervals after an exit command, including the first command
        # after resuming from a stopped or stale-camera interval.
        if self.state in ('ESCAPE', 'TURN_RIGHT', 'FINAL_STRAIGHT') and not self.exit_command_active:
            dt = 0.0

        if self.state == 'REVERSE_RIGHT':
            # After a stop, the first usable frame starts commanding reverse
            # again. Count only intervals that followed a reverse command.
            if self.last_reverse_command is None:
                dt = 0.0
            if self.elapsed + dt + 1e-9 >= p.reverse_right_s:
                last_command = self.last_reverse_command
                self.enter('PARKING_IN', now_ns, f'RIGHT_REVERSE_COMPLETE: {p.reverse_right_s:g}',
                           observation_stamp_ns=obs.stamp_ns)
                self.last_reverse_command = last_command
                dt = 0.0

        end_can_steer = obs.end.found and obs.end.y >= p.end_steering_y
        if self.state == 'SEARCHING_SPACE':
            self.observe_front(obs, now_ns)
            if self.missing_count >= p.space_missing_frames:
                self.enter('ALIGN_TO_SPACE', now_ns, f'SPACE_MISSING: {self.missing_count}',
                           observation_stamp_ns=obs.stamp_ns)
                dt = 0.0
            elif not obs.line.found:
                return self._wait('FRONT_BOUNDARY_MISSING', dt, now_ns)
        elif (self.state == 'PARKING_IN' and self.last_reverse_command is None
              and not (obs.space.found or end_can_steer)):
            return self._wait('REAR_PARKING_GEOMETRY_MISSING', dt, now_ns)

        self.loss_elapsed = 0.0
        self.reason = 'ACTIVE'
        self.elapsed += dt
        timeout = p.search_timeout_s if self.state == 'SEARCHING_SPACE' else p.maneuver_timeout_s
        if self.state != 'REVERSE_RIGHT' and self.elapsed >= timeout:
            return self.fail('STATE_TIMEOUT: ' + self.state, now_ns)

        if self.state == 'SEARCHING_SPACE':
            ex, ea = obs.line.x - p.front_target_x, axis_error(obs.line.yaw)
            self.errors = {'center': ex, 'yaw': ea}
            return self.command(p.front_position_gain * ex + p.front_angle_gain * ea, p.forward_pwm)

        if self.state == 'ALIGN_TO_SPACE':
            if obs.front_limit.found and obs.front_limit.y >= p.front_limit_stop_y:
                self.enter('DIRECTION_PAUSE', now_ns, 'FRONT_LIMIT_REACHED')
                return MotionCommand()
            if not obs.front_limit.found and self.elapsed + 1e-9 >= p.align_fallback_s:
                self.enter('DIRECTION_PAUSE', now_ns, f'FRONT_LIMIT_FALLBACK: {p.align_fallback_s:g}')
                return MotionCommand()
            return self.command(p.align_steering, p.forward_pwm)

        if self.state == 'DIRECTION_PAUSE':
            if self.elapsed < p.direction_pause_s:
                self.reason = 'DIRECTION_PAUSE'
                return MotionCommand()
            self.enter('REVERSE_RIGHT', now_ns, 'DIRECTION_PAUSE_COMPLETE', observation_stamp_ns=obs.stamp_ns)

        if self.state == 'REVERSE_RIGHT':
            self.last_reverse_command = self.command(p.max_steering, -p.reverse_pwm)
            return self.last_reverse_command

        if self.state == 'PARKING_IN':
            if obs.end.found and obs.end.y >= p.end_stop_y:
                self.enter('STOPPED', now_ns, 'REAR_END_REACHED')
                return MotionCommand()  # stop in THIS tick, never one more reverse
            if end_can_steer:
                ea = axis_error(obs.end.yaw, 0.0)
                self.errors = {'center': 0.0, 'yaw': ea}
                steer = -p.end_angle_gain * ea
            elif obs.space.found:
                ex, ea = obs.space.x - p.rear_target_x, axis_error(obs.space.yaw)
                self.errors = {'center': ex, 'yaw': ea}
                steer = -p.rear_position_gain * ex - p.rear_angle_gain * ea
            else:
                self.reason = 'REAR_PARKING_COMMAND_HELD'
                return self.last_reverse_command
            self.last_reverse_command = self.command(steer, -p.reverse_pwm)
            return self.last_reverse_command

        if self.state == 'ESCAPE':
            if self.elapsed + 1e-9 < p.escape_s:
                self.exit_command_active = True
                return self.command(speed=p.escape_pwm)
            self.enter('TURN_RIGHT', now_ns, 'ESCAPE_COMPLETE', observation_stamp_ns=obs.stamp_ns)
            if self.parallel_enabled:
                self.model = 'parallel'
                self.parallel_switch_ns = now_ns
                self.exit_command_active = True
                return self.command(p.max_steering, p.exit_pwm)

        if self.state == 'TURN_RIGHT':
            roadside_acquired = obs.parallel is not None and obs.parallel.roadside.found
            if not roadside_acquired and self.elapsed + 1e-9 < p.exit_turn_s:
                self.exit_command_active = True
                return self.command(p.max_steering, p.exit_pwm)
            if self.parallel_enabled:
                if roadside_acquired:
                    self.enter('PARALLEL_APPROACH_REAR_ROADSIDE', now_ns, 'PARALLEL_ROADSIDE_ACQUIRED',
                               observation_stamp_ns=obs.stamp_ns)
                else:
                    self.enter('PARALLEL_APPROACH', now_ns, f'EXIT_RIGHT_COMPLETE: {p.exit_turn_s:g}',
                               observation_stamp_ns=obs.stamp_ns)
                return self._approach_parallel(obs, rear, dt, now_ns, stale_cameras)
            self.enter('FINAL_STRAIGHT', now_ns, f'EXIT_RIGHT_COMPLETE: {p.exit_turn_s:g}',
                       observation_stamp_ns=obs.stamp_ns)

        if self.state == 'FINAL_STRAIGHT':
            if self.elapsed + 1e-9 >= p.exit_straight_s:
                self.enter('FINISHED', now_ns, 'FINAL_STRAIGHT_COMPLETE')
                return MotionCommand()
            self.exit_command_active = True
            return self.command(speed=p.exit_pwm)
        return self.fail('UNKNOWN_STATE', now_ns)
