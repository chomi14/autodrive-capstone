"""Pure camera parking FSM, inspired by 4th SKKU motion_parking.py.

No camera, ROS or serial effects. PWM is not velocity; steering is a signed
discrete actuator request, positive RIGHT before the installation sign.
"""
from dataclasses import dataclass, fields
import math

from skku_track_drive_pkg.messages import MotionCommand
from .observations import axis_error
from .parallel import PARALLEL_STATES, nearest_vehicle
from .status import reason_text


@dataclass(frozen=True)
class ControlConfig:
    calibration_confirmed: bool = False
    observation_timeout_s: float = 0.5
    observation_loss_fault_s: float = 5.0
    space_missing_frames: int = 5
    forward_pwm: int = 70
    reverse_pwm: int = 60
    exit_pwm: int = 70
    max_steering: int = 7
    steering_sign: int = 1
    front_target_x: float = 0.7
    rear_target_x: float = 0.5
    front_position_gain: float = 135.0
    front_angle_gain: float = 8.771929824561404
    rear_position_gain: float = 14.0
    rear_angle_gain: float = 16.0
    end_angle_gain: float = 50.0
    exit_position_gain: float = 0.5
    exit_angle_gain: float = 10.0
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
    outline_finish_y: float = 0.90
    final_straight_s: float = 2.5
    search_timeout_s: float = 60.0
    maneuver_timeout_s: float = 25.0
    # Parallel parking, continued from the perpendicular exit (ESCAPE).
    # Vehicle y values are ORIGINAL-image rows of a reference vehicle's
    # nearest point (0 top/far, 1 bottom/near); set them with the GUI teach buttons.
    parallel_enabled: bool = False
    pl_turn_steering: int = 7
    pl_turn_done_yaw_rad: float = 0.15
    pl_line_target_x: float = 0.25
    pl_position_gain: float = 14.0
    pl_angle_gain: float = 8.0
    pl_approach_pwm: int = 60
    pl_approach_timeout_s: float = 30.0
    pl_entry_vehicle_index: int = 2
    pl_entry_x: float = 0.80
    pl_entry_x_tolerance: float = 0.15
    pl_entry_y: float = 0.62
    pl_entry_hysteresis_y: float = 0.05
    pl_pause_s: float = 0.7
    pl_reverse_pwm: int = 60
    pl_arc_left_s: float = 2.0
    pl_arc_right_max_s: float = 3.0
    pl_rear_stop_y: float = 0.85
    pl_front_center_y: float = 0.78
    pl_rear_center_y: float = 0.80
    pl_center_tolerance_y: float = 0.02
    pl_adjust_pwm: int = 50
    pl_adjust_timeout_s: float = 8.0
    pl_front_min_y: float = 0.95
    pl_rear_min_y: float = 0.95
    pl_safety_x_min: float = 0.25
    pl_safety_x_max: float = 0.75
    pl_hold_s: float = 6.0
    pl_exit_pwm: int = 60
    pl_exit_right_s: float = 1.5
    pl_exit_left_s: float = 1.5
    pl_to_out_max_s: float = 10.0
    pl_out_overrun_s: float = 0.8

    def __post_init__(self):
        # Exact types catch quoted booleans/integers and NaNs before arming.
        for item in fields(self):
            value = getattr(self, item.name)
            if type(value) is not type(item.default) or (type(value) in (int, float) and not math.isfinite(value)):
                raise ValueError(f'Invalid type/value for control.{item.name}')
        if not 1 <= self.space_missing_frames <= 100:
            raise ValueError('Space missing count must be in 1..100')
        if not (1 <= self.max_steering <= 7 and self.steering_sign in (-1, 1)):
            raise ValueError('Invalid confirmation or steering limits')
        if not all(1 <= pwm <= 255 for pwm in (self.forward_pwm, self.reverse_pwm, self.exit_pwm)):
            raise ValueError('PWM must be in 1..255')
        if not -self.max_steering <= self.align_steering < 0:
            raise ValueError('align_steering must request a left turn within the output range')
        for name in ('front_target_x', 'rear_target_x', 'outline_finish_y', 'front_limit_stop_y'):
            if not 0 <= getattr(self, name) <= 1:
                raise ValueError(f'{name} outside normalized image')
        if not 0 <= self.end_steering_y < self.end_stop_y <= 1:
            raise ValueError('Require 0 <= end_steering_y < end_stop_y <= 1')
        if self.steering_deadband < 0:
            raise ValueError('steering_deadband must be nonnegative')
        for item in fields(self):
            if item.name.endswith('_s') and getattr(self, item.name) <= 0:
                raise ValueError(f'{item.name} must be positive')
        if self.stopped_hold_s < self.direction_pause_s:
            raise ValueError('stopped_hold_s must cover reverse-to-forward stop')
        self._validate_parallel()

    def _validate_parallel(self):
        if not all(1 <= getattr(self, name) <= 255 for name in
                   ('pl_approach_pwm', 'pl_reverse_pwm', 'pl_adjust_pwm', 'pl_exit_pwm')):
            raise ValueError('Parallel PWM must be in 1..255')
        if not 0 < abs(self.pl_turn_steering) <= self.max_steering:
            raise ValueError('pl_turn_steering must be a nonzero step within max_steering')
        if not 1 <= self.pl_entry_vehicle_index <= 4:
            raise ValueError('pl_entry_vehicle_index must be 1..4')
        for name in ('pl_line_target_x', 'pl_entry_x', 'pl_entry_y', 'pl_rear_stop_y',
                     'pl_front_center_y', 'pl_rear_center_y', 'pl_front_min_y', 'pl_rear_min_y',
                     'pl_safety_x_min', 'pl_safety_x_max'):
            if not 0 <= getattr(self, name) <= 1:
                raise ValueError(f'{name} outside normalized image')
        for name in ('pl_turn_done_yaw_rad', 'pl_entry_x_tolerance', 'pl_entry_hysteresis_y',
                     'pl_center_tolerance_y'):
            if not 0 < getattr(self, name) < 1:
                raise ValueError(f'{name} must be in (0, 1)')
        if self.pl_entry_y + self.pl_entry_hysteresis_y > 1:
            raise ValueError('pl_entry_y + pl_entry_hysteresis_y must stay inside the image')
        if self.pl_safety_x_min >= self.pl_safety_x_max:
            raise ValueError('pl_safety_x_min must be left of pl_safety_x_max')
        if not (self.pl_rear_stop_y < self.pl_rear_min_y and self.pl_rear_center_y < self.pl_rear_min_y
                and self.pl_front_center_y < self.pl_front_min_y):
            raise ValueError('Stop/center rows must be farther than the minimum-gap rows')
        # Rule 4.4.4: a valid parking state must be held for 5 seconds or more.
        if self.pl_hold_s < 5.0:
            raise ValueError('pl_hold_s must be at least 5 s (competition rule)')
        if self.parallel_enabled and (not self.exit_enabled or self.stopped_hold_s < 5.0):
            raise ValueError('Parallel parking requires exit_enabled and stopped_hold_s >= 5 s')


class CameraParkingCore:
    def __init__(self, config=None, require_calibration=True, on_transition=None):
        self.p = config or ControlConfig()
        self.require_calibration = require_calibration
        self.on_transition = on_transition
        self.state = 'SEARCHING_SPACE'
        self.transition = ''
        self.reset()

    def reset(self, now_ns=0, reason='RESET'):
        self.enter('SEARCHING_SPACE', now_ns, reason)
        self.search_frame_stamp = 0
        self._reset_parallel_tracking()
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
        self.last_reverse_command = None
        self.reason = reason
        if previous != state:
            self.transition = f'{previous} → {state} / {reason_text(reason)}'
            if self.on_transition is not None:
                self.on_transition(self.transition)

    def _reset_parallel_tracking(self):
        self.pl_passed = 0
        self.pl_entry_armed = False
        self.pl_rear_stamp = 0

    def fail(self, reason, now_ns):
        self.fault = reason
        self.enter('FAULT_STOP', now_ns, reason)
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
        self.last_reverse_command = None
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
        if (self.state == 'SEARCHING_SPACE' and self.was_armed
                and self.missing_count < self.p.space_missing_frames
                and obs.stamp_ns > self.search_frame_stamp
                and not self._observation_problem('front', obs, now_ns)):
            self.search_frame_stamp = obs.stamp_ns
            self.missing_count = 0 if obs.space_found else self.missing_count + 1

    def step(self, dt, now_ns, armed, front=None, rear=None, *, stale_cameras=()):
        p = self.p
        self.errors = {}
        dt = max(0.0, min(float(dt), .2))
        if not armed:
            self.was_armed = False
            self.missing_count = 0
            self.reason = 'DISARMED'
            return MotionCommand()
        if not self.was_armed:
            # A W/resume must wait for captures made AFTER W, including after S.
            self.barrier_ns = max(self.barrier_ns, now_ns)
            self.missing_count = 0
            self.last_reverse_command = None
            self.was_armed = True
        if self.state in ('FAULT_STOP', 'FINISHED'):
            self.reason = self.fault or 'FINISHED'
            return MotionCommand()
        if self.require_calibration and not p.calibration_confirmed:
            self.reason = 'CALIBRATION_NOT_CONFIRMED'
            return MotionCommand()

        if self.state == 'STOPPED':
            self.reason = 'PARKED'
            self.elapsed += dt
            if p.exit_enabled and self.elapsed >= p.stopped_hold_s:
                self.enter('ESCAPE', now_ns, 'PARKED_HOLD_COMPLETE')
            return MotionCommand()
        if self.state in PARALLEL_STATES:
            return self._parallel_step(dt, now_ns, front, rear, stale_cameras)

        camera = 'rear' if self.state in ('DIRECTION_PAUSE', 'REVERSE_RIGHT', 'PARKING_IN') else 'front'
        obs = rear if camera == 'rear' else front
        problem = self._observation_problem(camera, obs, now_ns, camera in stale_cameras)
        if problem:
            return self._wait(problem, dt, now_ns)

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
        elif self.state == 'TURN_RIGHT' and not obs.outline.found:
            return self._wait('EXIT_LINE_MISSING', dt, now_ns)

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
            if self.elapsed >= p.escape_s:
                self.enter('PL_TURN' if p.parallel_enabled else 'TURN_RIGHT', now_ns, 'ESCAPE_COMPLETE')
                return MotionCommand()
            return self.command(speed=p.exit_pwm)

        if self.state == 'TURN_RIGHT':
            if obs.outline.y >= p.outline_finish_y:
                self.enter('FINAL_STRAIGHT', now_ns, 'EXIT_LINE_REACHED')
                return MotionCommand()
            ex, ea = obs.outline.x - .5, axis_error(obs.outline.yaw, 0.0)
            self.errors = {'center': ex, 'yaw': ea}
            return self.command(p.exit_position_gain * ex + p.exit_angle_gain * ea, p.exit_pwm)

        if self.state == 'FINAL_STRAIGHT':
            if self.elapsed >= p.final_straight_s:
                self.enter('FINISHED', now_ns, 'FINAL_STRAIGHT_COMPLETE')
                return MotionCommand()
            return self.command(speed=p.exit_pwm)
        return self.fail('UNKNOWN_STATE', now_ns)

    # ------------------------------------------------------------------
    # Parallel parking. The target is the only empty slot with a reference
    # vehicle on BOTH sides, so it is the gap between the first and second
    # reference vehicles passed. Lines give heading/lateral offset; the
    # reference vehicles give the front/back position and the safety stop.
    # ------------------------------------------------------------------
    PL_CAMERAS = {'PL_APPROACH': ('front', 'rear'), 'PL_ADJUST': ('front', 'rear'),
                  'PL_ARC_LEFT': ('rear',), 'PL_ARC_RIGHT': ('rear',)}
    # Camera facing the direction of travel; a too-close vehicle there pauses
    # motion BEFORE any timer runs, so timed arcs never complete while blocked.
    PL_MOTION_CAMERA = {'PL_TURN': 'front', 'PL_APPROACH': 'front', 'PL_ARC_LEFT': 'rear',
                        'PL_EXIT_RIGHT': 'front', 'PL_EXIT_LEFT': 'front',
                        'PL_TO_OUT': 'front', 'PL_OUT_OVERRUN': 'front'}
    PL_OWN_TIMERS = ('PL_APPROACH', 'PL_ARC_LEFT', 'PL_ARC_RIGHT', 'PL_ADJUST',
                     'PL_EXIT_RIGHT', 'PL_EXIT_LEFT', 'PL_TO_OUT', 'PL_OUT_OVERRUN')

    def _pl_blocked(self, obs, camera):
        p = self.p
        vehicle = nearest_vehicle(obs.vehicles, p.pl_safety_x_min, p.pl_safety_x_max)
        limit = p.pl_front_min_y if camera == 'front' else p.pl_rear_min_y
        return vehicle is not None and vehicle.y >= limit

    def _pl_track_entry(self, rear):
        """Count reference vehicles that recede past pl_entry_y in the rear view."""
        p = self.p
        if rear.stamp_ns <= self.pl_rear_stamp:
            return self.pl_passed >= p.pl_entry_vehicle_index
        self.pl_rear_stamp = rear.stamp_ns
        if any(v.truncated for v in rear.vehicles):
            self.pl_entry_armed = True  # a vehicle is beside the rear camera
        vehicle = nearest_vehicle(rear.vehicles)
        if vehicle is not None:
            if vehicle.y >= p.pl_entry_y + p.pl_entry_hysteresis_y:
                self.pl_entry_armed = True
            elif self.pl_entry_armed and vehicle.y <= p.pl_entry_y:
                self.pl_entry_armed = False
                if abs(vehicle.x - p.pl_entry_x) <= p.pl_entry_x_tolerance:
                    self.pl_passed += 1
        return self.pl_passed >= p.pl_entry_vehicle_index

    def _parallel_step(self, dt, now_ns, front, rear, stale_cameras):
        p = self.p
        state = self.state
        if state in ('PL_PAUSE', 'PL_HOLD'):
            self.loss_elapsed = 0.0
            self.elapsed += dt
            if state == 'PL_PAUSE':
                self.reason = 'PL_PAUSE'
                if self.elapsed >= p.pl_pause_s:
                    self.enter('PL_ARC_LEFT', now_ns, 'PL_PAUSE_COMPLETE')
            else:
                self.reason = 'PL_PARKED'
                if self.elapsed >= p.pl_hold_s:
                    self.enter('PL_EXIT_RIGHT', now_ns, 'PL_HOLD_COMPLETE')
            return MotionCommand()

        observations = {'front': front, 'rear': rear}
        for camera in self.PL_CAMERAS.get(state, ('front',)):
            problem = self._observation_problem(camera, observations[camera], now_ns, camera in stale_cameras)
            if problem:
                return self._wait(problem, dt, now_ns)
        if state == 'PL_APPROACH' and not front.roadside.found:
            return self._wait('PL_ROADSIDE_MISSING', dt, now_ns)
        if state == 'PL_ADJUST':
            front_vehicle, rear_vehicle = nearest_vehicle(front.vehicles), nearest_vehicle(rear.vehicles)
            if front_vehicle is None and rear_vehicle is None:
                return self._wait('PL_REFERENCE_VEHICLES_MISSING', dt, now_ns)
        # PL_ARC_RIGHT is exempt: its rear stop row is farther than the minimum
        # gap, so it ends the arc (to PL_ADJUST) before a block could occur.
        motion = self.PL_MOTION_CAMERA.get(state)
        if motion and self._pl_blocked(observations[motion], motion):
            return self._wait('PL_FRONT_TOO_CLOSE' if motion == 'front' else 'PL_REAR_TOO_CLOSE', dt, now_ns)

        self.loss_elapsed = 0.0
        self.reason = 'ACTIVE'
        self.elapsed += dt
        if state not in self.PL_OWN_TIMERS and self.elapsed >= p.maneuver_timeout_s:
            return self.fail('STATE_TIMEOUT: ' + state, now_ns)

        if state == 'PL_TURN':
            line = front.roadside
            if line.found:
                self.errors = {'yaw': axis_error(line.yaw)}
            if line.found and abs(axis_error(line.yaw)) <= p.pl_turn_done_yaw_rad:
                self.enter('PL_APPROACH', now_ns, 'PL_ROW_ALIGNED', observation_stamp_ns=front.stamp_ns)
                self._reset_parallel_tracking()
                return MotionCommand()
            return self.command(p.pl_turn_steering, p.pl_approach_pwm)

        if state == 'PL_APPROACH':
            if self.elapsed >= p.pl_approach_timeout_s:
                return self.fail('STATE_TIMEOUT: ' + state, now_ns)
            if self._pl_track_entry(rear):
                self.enter('PL_PAUSE', now_ns, f'PL_ENTRY_REACHED: {self.pl_passed}')
                return MotionCommand()
            ex, ea = front.roadside.x - p.pl_line_target_x, axis_error(front.roadside.yaw)
            self.errors = {'center': ex, 'yaw': ea, 'passed': self.pl_passed}
            return self.command(p.pl_position_gain * ex + p.pl_angle_gain * ea,
                                 p.pl_approach_pwm)

        if state == 'PL_ARC_LEFT':
            if self.elapsed >= p.pl_arc_left_s:
                self.enter('PL_ARC_RIGHT', now_ns, f'PL_ARC_LEFT_COMPLETE: {p.pl_arc_left_s:g}',
                           observation_stamp_ns=rear.stamp_ns)
                return MotionCommand()
            return self.command(-p.max_steering, -p.pl_reverse_pwm)

        if state == 'PL_ARC_RIGHT':
            vehicle = nearest_vehicle(rear.vehicles)
            if vehicle is not None:
                self.errors = {'rear_y': vehicle.y}
            if vehicle is not None and vehicle.y >= p.pl_rear_stop_y:
                self.enter('PL_ADJUST', now_ns, 'PL_REAR_STOP_REACHED')
                return MotionCommand()
            if self.elapsed >= p.pl_arc_right_max_s:
                self.enter('PL_ADJUST', now_ns, f'PL_ARC_RIGHT_TIME_LIMIT: {p.pl_arc_right_max_s:g}')
                return MotionCommand()
            return self.command(p.max_steering, -p.pl_reverse_pwm)

        if state == 'PL_ADJUST':
            front_error = None if front_vehicle is None else front_vehicle.y - p.pl_front_center_y
            rear_error = None if rear_vehicle is None else rear_vehicle.y - p.pl_rear_center_y
            # Positive balance: the rear vehicle is relatively closer -> move forward.
            balance = (rear_error or 0.0) - (front_error or 0.0)
            self.errors = {'front': front_error, 'rear': rear_error, 'balance': balance}
            if abs(balance) <= p.pl_center_tolerance_y:
                self.enter('PL_HOLD', now_ns, 'PL_CENTERED')
                return MotionCommand()
            if self.elapsed >= p.pl_adjust_timeout_s:
                self.enter('PL_HOLD', now_ns, f'PL_ADJUST_TIMEOUT: {p.pl_adjust_timeout_s:g}')
                return MotionCommand()
            camera, obs = ('front', front) if balance > 0 else ('rear', rear)
            if self._pl_blocked(obs, camera):
                self.enter('PL_HOLD', now_ns, 'PL_ADJUST_BLOCKED')
                return MotionCommand()
            return self.command(0.0, p.pl_adjust_pwm if balance > 0 else -p.pl_adjust_pwm)

        if state == 'PL_EXIT_RIGHT':
            if self.elapsed >= p.pl_exit_right_s:
                self.enter('PL_EXIT_LEFT', now_ns, 'PL_EXIT_RIGHT_COMPLETE', observation_stamp_ns=front.stamp_ns)
                return MotionCommand()
            return self.command(p.max_steering, p.pl_exit_pwm)

        if state == 'PL_EXIT_LEFT':
            if self.elapsed >= p.pl_exit_left_s:
                self.enter('PL_TO_OUT', now_ns, 'PL_EXIT_LEFT_COMPLETE', observation_stamp_ns=front.stamp_ns)
                return MotionCommand()
            return self.command(-p.max_steering, p.pl_exit_pwm)

        if state == 'PL_TO_OUT':
            outline = front.outline
            if outline.found and outline.y >= p.outline_finish_y:
                self.enter('PL_OUT_OVERRUN', now_ns, 'EXIT_LINE_REACHED', observation_stamp_ns=front.stamp_ns)
                return MotionCommand()
            if self.elapsed >= p.pl_to_out_max_s:
                return self.fail('PL_OUT_LINE_NOT_FOUND', now_ns)
            steer = 0.0
            if outline.found:
                ex, ea = outline.x - .5, axis_error(outline.yaw, 0.0)
                self.errors = {'center': ex, 'yaw': ea}
                steer = p.exit_position_gain * ex + p.exit_angle_gain * ea
            return self.command(steer, p.pl_exit_pwm)

        if state == 'PL_OUT_OVERRUN':
            if self.elapsed >= p.pl_out_overrun_s:
                self.enter('FINISHED', now_ns, 'PL_OUT_REACHED')
                return MotionCommand()
            return self.command(0.0, p.pl_exit_pwm)
        return self.fail('UNKNOWN_STATE', now_ns)
