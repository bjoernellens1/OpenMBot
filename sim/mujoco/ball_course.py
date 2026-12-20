"""Replay a forward course with steering and a final stop on the inflatable sphere."""

import argparse
from contextlib import nullcontext
from dataclasses import asdict, replace
import json
import math
from pathlib import Path

import mujoco
import numpy as np
from scipy.interpolate import RegularGridInterpolator
from scipy.spatial.transform import Rotation

from sim.mujoco.ball_balance import SHIELD_DT, WRITE_DT, Trial
from sim.mujoco.ball_compliance import INFLATABLE
from sim.mujoco.ball_controls import loaded_equilibrium, preload_placement, support_signature
from sim.mujoco.ball_learning import TICKS_PER_WRITE, attitude, write_report
from sim.mujoco.ball_navigation import (
    IMU_TICKS, RestImuCalibration, SimulatedImuNoise, calibrate_rest_imu, simulated_imu,
)
from sim.mujoco.ball_ribs import GYM_BALL_RINGS, RibbedGrip
from sim.mujoco.ball_stationary import (
    CHECKPOINT, LARGE_CHECKPOINT, RECOVERY_CHECKPOINT, ROLL_CHECKPOINT, RollRecovery, StationaryFeedback,
)
from sim.mujoco.drive import ShieldDrive

COURSE_CHECKPOINT = CHECKPOINT.with_name("stock-inflatable-course-policy.json")
FIRST_SPEED = .012
SECOND_SPEED = .009
STOP_WINDOW = 30.


def cosine_window(fraction):
    return .5 - .5*np.cos(np.pi*np.clip(fraction, 0., 1.))


class Course:
    """Two forward speeds joined by a ninety-degree turn and a smooth brake."""

    turn_count = 1
    pause_windows = ()

    def __init__(self, path_m, turn_deg):
        self.path_m = path_m
        self.turn_deg = turn_deg
        self.ramp_s = 6.
        self.turn_rate = math.copysign(1.6, turn_deg)
        self.turn_start_s = 1.5 + self.ramp_s + 1.
        self.turn_end_s = self.turn_start_s + abs(turn_deg)/abs(self.turn_rate) + 3.
        self.shift_s = self.turn_start_s + 30.
        first_leg_extra = (FIRST_SPEED-SECOND_SPEED)*(self.shift_s-1.5)
        self.brake_s = max(self.shift_s+10., 1.5+(path_m-first_leg_extra)/SECOND_SPEED)
        self.stop_s = self.brake_s + self.ramp_s

    def reference(self, elapsed):
        turn_ramp_s = 3.
        yaw_rate = (self.turn_rate*cosine_window((elapsed-self.turn_start_s)/turn_ramp_s)*
                    cosine_window((self.turn_end_s-elapsed)/turn_ramp_s))
        speed = FIRST_SPEED+(SECOND_SPEED-FIRST_SPEED)*cosine_window((elapsed-self.shift_s)/7.)
        speed *= (cosine_window((elapsed-1.5)/self.ramp_s)*
                  (1.-cosine_window((elapsed-self.brake_s)/self.ramp_s)))
        return speed, yaw_rate


class AlternatingCourse(Course):
    """Keep driving through alternating turns before braking once at the end."""

    def __init__(self, turns, first_turn_deg):
        super().__init__(1.18, first_turn_deg)
        self.turn_count = turns
        self.first_turn_deg = first_turn_deg
        self.turn_period_s = 90.
        self.turn_start_s = 18.5
        self.turn_span_s = abs(first_turn_deg)/abs(self.turn_rate)+3.
        self.turn_end_s = self.turn_start_s+(turns-1)*self.turn_period_s+self.turn_span_s
        self.brake_s = self.turn_end_s+25.
        self.stop_s = self.brake_s+self.ramp_s
        self.turn_deg = first_turn_deg if turns % 2 else 0.
        self._speed_shift_s = 30.
        self._shift_ramp_s = 7.
        speed_changes_m = sum(
            (SECOND_SPEED-FIRST_SPEED)*(-1)**i *
            (self.stop_s-self.turn_start_s-i*self.turn_period_s-self._speed_shift_s-self._shift_ramp_s/2.)
            for i in range(turns)
        )
        final_speed = SECOND_SPEED if turns % 2 else FIRST_SPEED
        # Each cosine ramp contributes half its duration at the plateau speed.
        self.path_m = (FIRST_SPEED*(self.stop_s-1.5-self.ramp_s/2.)
                       +speed_changes_m-final_speed*self.ramp_s/2.)

    def reference(self, elapsed):
        from_first_turn = elapsed-self.turn_start_s
        turn = min(self.turn_count-1, max(0, int(from_first_turn/self.turn_period_s)))
        local = from_first_turn-turn*self.turn_period_s
        yaw_rate = ((-1)**turn*self.turn_rate*cosine_window(local/3.)*
                    cosine_window((self.turn_span_s-local)/3.))
        initial, shifted = (SECOND_SPEED, FIRST_SPEED) if turn % 2 else (FIRST_SPEED, SECOND_SPEED)
        speed = initial+(shifted-initial)*cosine_window((local-self._speed_shift_s)/self._shift_ramp_s)
        speed *= (cosine_window((elapsed-1.5)/self.ramp_s)*
                  (1.-cosine_window((elapsed-self.brake_s)/self.ramp_s)))
        return speed, yaw_rate


class PausedCourse:
    """Insert a stopped hold on each straight leg between turns."""

    def __init__(self, base, pause_seconds):
        self.base = base
        self.ramp_s = base.ramp_s
        self.extra_s = pause_seconds + self.ramp_s
        first_hold = base.turn_start_s + base.turn_span_s + 4. + self.ramp_s
        starts = (first_hold + i*(base.turn_period_s+self.extra_s)
                  for i in range(base.turn_count-1))
        self.pause_windows = tuple((start, start+pause_seconds, base.first_turn_deg if i%2 == 0 else 0.)
                                   for i, start in enumerate(starts))
        total_pause = len(self.pause_windows)*self.extra_s
        self.brake_s = base.brake_s + total_pause
        self.stop_s = base.stop_s + total_pause
        self.turn_count = base.turn_count
        self.turn_deg = base.turn_deg
        self.path_m = base.path_m

    def reference(self, elapsed):
        # Scale the course clock and its derivative together to preserve the spatial path.
        offset = 0.
        for hold, resume, _ in self.pause_windows:
            brake = hold-self.ramp_s
            if elapsed < brake:
                break
            if hold <= elapsed < resume:
                return 0., 0.
            if elapsed < resume+self.ramp_s:
                braking = elapsed < hold
                phase_start = brake if braking else resume
                fraction = (elapsed-phase_start)/self.ramp_s
                ramp_area = math.sin(math.pi*fraction)/math.pi
                travelled = .5*(fraction+ramp_area if braking else 1.+fraction-ramp_area)
                speed, yaw_rate = self.base.reference(brake-offset+self.ramp_s*travelled)
                scale = .5*(1.+math.cos(math.pi*fraction) if braking else 1.-math.cos(math.pi*fraction))
                return scale*speed, scale*yaw_rate
            offset += self.extra_s
        return self.base.reference(elapsed-offset)


def _transfer_geometry(trial, stationary, references):
    """Rebase precomputed poses using the size and mass specified at setup."""
    ball = trial.ball
    if ball.diameter_mm == INFLATABLE.diameter_mm:
        return stationary, references

    calibration_ball = replace(INFLATABLE, diameter_mm=ball.diameter_mm,
                               mass_kg=ball.mass_kg, tire_segments=ball.tire_segments)
    original_pose = np.asarray(stationary["equilibrium_qpos"])
    fitted_pose = loaded_equilibrium(Trial(calibration_ball))
    center = slice(trial.ball_qpos, trial.ball_qpos+3)
    nominal = Rotation.from_quat(original_pose[3:7], scalar_first=True)
    fitted = Rotation.from_quat(fitted_pose[3:7], scalar_first=True)
    arm_delta = (fitted.inv().apply(fitted_pose[:3]-fitted_pose[center])-
                 nominal.inv().apply(original_pose[:3]-original_pose[center]))
    height_delta = fitted_pose[trial.ball_qpos+2]-original_pose[trial.ball_qpos+2]
    linear_rate = int(trial.model.joint("sphere_free").dofadr[0])
    horizontal_spin = slice(linear_rate+3, linear_rate+5)

    transferred = []
    for reference in references:
        pose = np.asarray(reference["eq"]).copy()
        orientation = Rotation.from_quat(pose[3:7], scalar_first=True)
        updated_orientation = fitted * nominal.inv() * orientation
        arm = orientation.inv().apply(pose[:3]-pose[center]) + arm_delta
        pose[trial.ball_qpos+2] += height_delta
        pose[:3] = pose[center] + updated_orientation.apply(arm)
        pose[3:7] = updated_orientation.as_quat(scalar_first=True)
        velocity = np.asarray(reference["v"]).copy()
        velocity[horizontal_spin] *= INFLATABLE.radius / ball.radius
        transferred.append(dict(reference, eq=pose, v=velocity))
    return dict(stationary, equilibrium_qpos=fitted_pose), transferred


class CourseFeedback(StationaryFeedback):
    """Use the stock-sensor estimator with rolling and stopped references."""

    def __init__(self, trial, checkpoint, course):
        self.course = course
        self.course_gains = checkpoint["tracking"]
        self.brake_gains = checkpoint["stopping"]
        stationary, rows = _transfer_geometry(trial, json.loads(CHECKPOINT.read_text()), checkpoint["references"])
        self.residual = np.asarray(json.loads(RECOVERY_CHECKPOINT.read_text())["duty_gain"])
        reference_trial = trial
        if trial.ball.axis_scale is not None:
            reference_trial = Trial(replace(trial.ball, axis_scale=None), trial.model.opt.timestep)
        super().__init__(reference_trial, dict(stationary, velocity_filter_s=self.course_gains["velocity_filter_s"],
                                               yaw_gain=self.course_gains["yaw_gain"]))
        self.rolling_alpha = self.alpha
        self.stop_alpha = np.exp(-WRITE_DT/self.brake_gains["velocity_filter_s"])
        self.balance_pitch = attitude(np, stationary["equilibrium_qpos"])[1]
        self.ball_qpos = trial.ball_qpos

        speeds, rates = checkpoint["speed_grid_mps"], checkpoint["yaw_grid_deg_s"]
        grid_shape = len(speeds), len(rates)
        quantities = ("eq", "v", "duty", "volt", "k")
        arrays = {}
        for name in quantities:
            values = np.asarray([row[name] for row in rows])
            arrays[name] = values.reshape((*grid_shape, *values.shape[1:]))
        self.references = {name: RegularGridInterpolator((speeds, rates), values)
                           for name, values in arrays.items()}
        zero = speeds.index(0.), rates.index(0.)
        self.rest = {name: values[zero].copy() for name, values in arrays.items()}
        self.rest["eq"] = np.asarray(stationary["equilibrium_qpos"])

        self.path_position = np.zeros(3)
        self.path_heading = 0.
        self.previous_reference = 0., 0.
        self.stop_anchor = None
        self.previous_rate = np.zeros(2)

    def _measure_wheel_rate(self, encoder_degrees):
        rate = super()._measure_wheel_rate(encoder_degrees)
        if self.stop_anchor is not None:
            rate += self.brake_gains["encoder_smoothing"]*(self.previous_rate-rate)
        self.previous_rate = rate
        return rate

    def command_on_course(self, encoder, drive, elapsed):
        if elapsed >= self.course.stop_s or any(start <= elapsed < end for start, end, _ in self.course.pause_windows):
            self.previous_reference = 0., 0.
            return self.command_stopped(encoder, drive.voltage, drive.commands, drive.tick_ms)
        if self.stop_anchor is not None:
            # Resume the same observer and planned pose with the moving velocity filter.
            self.stop_anchor = None
            self.alpha = self.rolling_alpha
        super().command(encoder, drive.voltage, drive.commands, drive.tick_ms)

        speed, yaw_rate = self.course.reference(elapsed)
        last_speed, last_rate = self.previous_reference
        angular_step = .5*np.deg2rad(last_rate+yaw_rate)*WRITE_DT if elapsed else 0.
        mid_heading = self.path_heading+.5*angular_step
        self.path_heading += angular_step
        if elapsed:
            self.path_position += .5*(last_speed+speed)*WRITE_DT*np.array(
                (np.cos(mid_heading), np.sin(mid_heading), 0.))
        self.previous_reference = speed, yaw_rate
        ref = ({name: values((speed, yaw_rate)) for name, values in self.references.items()}
               if abs(speed)>1e-9 or abs(yaw_rate)>1e-9 else self.rest)
        return self._tracking_command(ref)

    def command_stopped(self, encoder, voltage, command_history, tick, *,
                        return_speed=0., tracking_blend=0.):
        """Keep the stopped controller's observer current and return its duty request."""
        if self.stop_anchor is None:
            self.stop_anchor = self.position.copy()
            self.previous_rate = self.state[self.wheel_rates].copy()
            self.alpha = self.stop_alpha
        super().command(encoder, voltage, command_history, tick)
        if return_speed <= 0. or tracking_blend <= 0.:
            return self._stop_command()

        measured_state = self.state.copy()
        stopped = self._stop_command()
        self.state[:] = measured_state
        self.path_position[:] = self.position
        reference = {name: values((return_speed, 0.)) for name, values in self.references.items()}
        return (1.-tracking_blend)*stopped+tracking_blend*self._tracking_command(reference)

    def _tracking_command(self, reference):
        n, s = self.nv, self.sphere_rate
        frame = Rotation.from_euler("z", -self.path_heading)
        orientation = frame*self.rotation
        target_rotation = Rotation.from_quat(reference["eq"][3:7], scalar_first=True)
        origin = reference["eq"][self.ball_qpos:self.ball_qpos+3]
        target_arm = reference["eq"][:3]-origin
        position = frame.apply(self.position-self.path_position)
        self.state[:3] = orientation.apply(self.arm)-target_arm+position
        self.state[3:6] = (target_rotation.inv()*orientation).as_rotvec()
        self.state[s:s+3] = position
        self.state[n:n+3] = frame.apply(self.velocity)-reference["v"][:3]
        self.state[n+3:n+6] = self.last_gyro-reference["v"][3:6]
        self.state[self.wheel_rates] -= reference["v"][self.wheel_rates-n]
        self.state[n+s:n+s+3] = frame.apply(self.last_ball_velocity)-reference["v"][s:s+3]
        self.state[n+s+3:n+s+6] = frame.apply(self.state[n+s+3:n+s+6])-reference["v"][s+3:s+6]
        self.state[2*n:2*n+2] -= reference["volt"]
        self.state[2*n+2:] -= np.tile(reference["duty"], self.delay)
        self.state[[5, n+5]] *= self.yaw_gain
        mix = self.course_gains["scheduled_gain_fraction"]
        gain = (1.-mix)*self.gain+mix*reference["k"]
        return reference["duty"]-gain@self.state+self.course_gains["residual_fraction"]*(
            self.residual@self._residual_features())

    def _residual_features(self):
        roll, pitch = self.last_tilt
        return np.r_[10.*roll, 10.*(pitch-self.balance_pitch), self.last_gyro,
                     self.heading-self.path_heading]

    def _stop_command(self):
        g = self.brake_gains
        n, s = self.nv, self.sphere_rate
        frame = Rotation.from_euler("z", -self.path_heading)
        orientation = frame*self.rotation
        eq = self.rest["eq"]
        target_rotation = Rotation.from_quat(eq[3:7], scalar_first=True)
        target_arm = eq[:3]-eq[self.ball_qpos:self.ball_qpos+3]
        position = frame.apply(self.position-self.stop_anchor)
        self.state[:3] = g["arm_gain"]*(frame.apply(self.rotation.apply(self.arm))-target_arm)+position
        self.state[3:6] = (target_rotation.inv()*orientation).as_rotvec()
        self.state[5] *= g["yaw_angle_gain"]
        self.state[s:s+3] = position
        self.state[n:n+3] = frame.apply(self.velocity)
        self.state[n+3:n+6] = self.last_gyro
        self.state[n+5] *= g["yaw_rate_gain"]
        self.state[n+s:n+s+3] = frame.apply(self.last_ball_velocity)
        self.state[n+s+3:n+s+6] = g["spin_gain"]*frame.apply(self.state[n+s+3:n+s+6])
        gain = .5*(self.gain+self.rest["k"])
        output = -gain@self.state+.5*(self.residual@self._residual_features())
        roll = self.last_tilt[0]
        heading_error = self.heading-self.path_heading
        correction = np.array((g["roll_correction"], g["roll_rate_correction"],
                               g["yaw_rate_correction"], g["heading_correction"]))
        differential = (.5*(output[0]-output[1])*g["differential_gain"]+
                        correction@np.array((10.*roll, self.last_gyro[0], self.last_gyro[2], heading_error)))
        lean = min(1., np.hypot(abs(roll)/g["roll_softness_rad"], abs(self.last_gyro[0])/.18))
        demand = max(lean, min(1., abs(heading_error)/np.deg2rad(4.)))
        differential *= g["differential_floor"]+(1.-g["differential_floor"])*demand
        limit = g["differential_limit"]
        differential = limit*np.tanh(differential/limit)
        return np.mean(output)+differential*np.array((1., -1.))


class CourseRecovery(CourseFeedback):
    """Catch a sideways lean and rejoin the moving course without a heading step."""

    def __init__(self, trial, checkpoint, course):
        if trial.ball.diameter_mm != 600:
            raise ValueError("The course recovery calibration uses a 600 mm sphere")
        super().__init__(trial, checkpoint, course)
        catch = json.loads(LARGE_CHECKPOINT.read_text())
        catch["roll_recovery"] = json.loads(ROLL_CHECKPOINT.read_text())["capture"]
        self.capture = RollRecovery(trial, catch)
        self.elapsed = 0.
        self.recovery_s = None
        self.handoff_s = None
        self.rejoin_s = None
        self.heading_offset = 0.
        self.recovery_starts = []

    def sample(self, tilt, gyro, accel):
        super().sample(tilt, gyro, accel)
        self.capture.sample(tilt, gyro, accel)

    def command_on_course(self, encoder, drive, elapsed):
        self.elapsed = elapsed
        tracking = super().command_on_course(encoder, drive, elapsed)
        roll, pitch = self.last_tilt
        gx, gy, gz = self.last_gyro
        roll_rate = gx-(gy*np.sin(roll)+gz*np.cos(roll))*np.tan(pitch)
        ready = not self.recovery_starts or elapsed-self.recovery_starts[-1] >= 3.5
        if (self.recovery_s is None and ready and elapsed < self.course.stop_s and
                abs(roll) >= np.deg2rad(.60) and roll*roll_rate > 0. and
                abs(roll+.18*roll_rate) >= np.deg2rad(1.5)):
            self.recovery_s = elapsed
            self.recovery_starts.append(elapsed)
            self.capture.reference_heading = self.heading
            self.capture.position[:] = 0.
            self.capture.release_roll = np.copysign(max(abs(roll), np.deg2rad(1.76)), roll)
            self.capture.turning = True
            self.capture.capture["turn_limit_s"] = elapsed+.58

        # Advance the recovery estimator even when its duty request is idle.
        caught = self.capture.command(encoder, drive.voltage, drive.commands, drive.tick_ms)
        if self.recovery_s is None:
            return tracking
        if (self.handoff_s is None and not self.capture.turning and elapsed-self.recovery_s >= .60 and
                abs(roll) < np.deg2rad(.85) and abs(pitch-self.capture.pitch_target) < np.deg2rad(2.6) and
                np.linalg.norm(self.last_gyro) < .42 and np.linalg.norm(self.velocity) < .055):
            self.handoff_s = self.rejoin_s = elapsed
            self.heading_offset = self.heading-self.path_heading
        if self.handoff_s is None:
            return caught
        blend = np.clip(elapsed-self.handoff_s, 0., 1.)
        if blend >= 1.:
            self.recovery_s = self.handoff_s = None
        return (1.-blend)*caught+blend*tracking

    def _tracking_command(self, reference):
        if self.rejoin_s is None:
            return super()._tracking_command(reference)
        # Keep integrating the original course while restoring its heading gradually.
        planned = self.path_heading
        self.path_heading += self.heading_offset*np.exp(-(self.elapsed-self.rejoin_s)/2.)
        try:
            return super()._tracking_command(reference)
        finally:
            self.path_heading = planned


def replay(course, checkpoint, *, dt=.001, accel_bias=(0., 0., 0.), bias_drift=(0., 0., 0.),
           calibrate=True, ball_properties=None, tilt=(0., 0.), motor_scale=1., trace=None,
           stop_window_s=STOP_WINDOW, recover_turns=False, sphere_pushes=(),
           gyro_bias=(0., 0., 0.), calibrate_gyro=True, imu_noise=(0., 0., 0.), noise_seed=0,
           rib_grip_variation=0., rib_axis_deg=35., ball_phase_deg=(0., 0., 0.),
           ball_velocity_xy=(0., 0.), preload=False):
    """Replay the course, using the true pose only to score and log the run."""
    if not 0. <= rib_grip_variation < 1. or not math.isfinite(rib_axis_deg):
        raise ValueError("Rib grip variation must be in [0, 1) and the axis angle must be finite")
    properties = dict(ball_properties or {}, tire_segments=checkpoint["tire_segments"])
    ball = replace(INFLATABLE, **properties)
    if rib_grip_variation and not any(ball_phase_deg):
        ball_phase_deg = (rib_axis_deg, 0., 0.)
    trial = Trial(ball, dt, ball_phase_deg=ball_phase_deg)
    if checkpoint["duty_cap"] != trial.plant.duty_limit:
        raise ValueError("the course checkpoint and motor plant use different duty caps")
    if motor_scale != 1.:
        trial.plant = replace(trial.plant, stall_torque_nm=trial.plant.stall_torque_nm*motor_scale,
                              brake_torque_nm=trial.plant.brake_torque_nm*motor_scale)
        trial.drive = ShieldDrive(trial.plant)
    trial.reset(roll_deg=tilt[0], pitch_deg=tilt[1], ball_velocity_xy=ball_velocity_xy)
    placement = preload_placement(trial) if preload else None
    d, m, drive = trial.data, trial.model, trial.drive
    ribbed_grip = None
    if rib_grip_variation:
        ribbed_grip = RibbedGrip(trial, rib_grip_variation)
        rib_axis_tilt = math.degrees(math.acos(np.clip(d.xmat[trial.sphere, 8], -1., 1.)))
    calibration = (calibrate_rest_imu(accel_bias, dt, ball.tire_segments, gyro_bias=gyro_bias)
                   if calibrate else RestImuCalibration(np.zeros(3), np.zeros(3), None))
    residual_bias = (np.asarray(accel_bias)-calibration.accel_bias)+np.asarray(bias_drift)
    measured_gyro_bias = calibration.gyro_bias if calibrate_gyro else np.zeros(3)
    residual_gyro_bias = np.asarray(gyro_bias)-measured_gyro_bias
    noise = SimulatedImuNoise(imu_noise, noise_seed)
    controller_type = CourseRecovery if recover_turns else CourseFeedback
    controller = controller_type(trial, checkpoint, course)
    pulses = [(start, width, np.asarray((fx, fy))) for start, width, fx, fy in sphere_pushes]
    b, s = trial.ball_qpos, controller.sphere_rate
    xy_start = d.qpos[b:b+2].copy()
    old_xy = xy_start.copy()
    force = np.zeros(6)
    count = 0
    traveled = along = tracking_error = duty = quiet = stop_drift = heading = 0.
    slip_squared = 0.
    slip_count = 0
    stop_origin = None
    pauses = [dict(start_s=start, resume_s=end, target_heading_deg=target, hold_s=0.,
                   terminal_quiet_s=0., drift_m=0.) for start, end, target in course.pause_windows]
    pause_index = 0
    pause_origin = None
    plateau_samples = {FIRST_SPEED: [], SECOND_SPEED: []}
    duration = course.stop_s+stop_window_s
    reason = "window_complete"
    for tick in range(round(duration/SHIELD_DT)):
        elapsed = tick*SHIELD_DT
        if pulses:
            applied = d.xfrc_applied[trial.sphere, :2]
            applied[:] = 0.
            for start, width, force_xy in pulses:
                phase = (elapsed-start)/width
                if 0. < phase < 1.:
                    applied += force_xy*np.sin(np.pi*phase)**2
        if tick % IMU_TICKS == 0:
            measured_tilt, gyro, accel = simulated_imu(d, residual_bias)
            controller.sample(*noise.apply(measured_tilt, gyro+residual_gyro_bias, accel))
        ang = d.qpos[trial.wheel_angles]
        write_tick = tick % TICKS_PER_WRITE == 0
        if write_tick:
            request = controller.command_on_course(np.rint(np.rad2deg(ang)), drive, elapsed)
            drive.command(request, ang)
        d.ctrl[:] = drive.advance(d.qvel[trial.wheel_rates])
        duty = max(duty, float(np.max(np.abs(drive.duty))))
        if ribbed_grip is not None:
            ribbed_grip.update()
        mujoco.mj_step(m, d, trial.physics_per_tick)
        mujoco.mj_forward(m, d)
        support = support_signature(trial, force)
        supported = support >= 0 and support & 3 == 3
        xy = d.qpos[b:b+2]
        if trace is not None and (write_tick or not supported):
            speed, _ = course.reference(elapsed)
            trace.write(json.dumps({"time_s": (tick+1)*SHIELD_DT, "qpos": d.qpos.tolist(),
                                    "sphere_xy_m": (xy-xy_start).tolist(), "speed_mps": speed,
                                    "target_xy_m": controller.path_position[:2].tolist(),
                                    "target_heading_deg": math.degrees(controller.path_heading),
                                    "support": support})+"\n")
        if not supported:
            reason = "chassis_contact" if support < 0 else "driven_tire_liftoff"
            break
        count += 1
        traveled += float(np.linalg.norm(xy-old_xy))
        old_xy = xy.copy()
        nose = d.xmat[trial.chassis].reshape(3, 3)[:2, 0]
        nose = nose/np.linalg.norm(nose)
        actual_speed = float(nose@d.qvel[s:s+2])
        along += actual_speed*SHIELD_DT
        heading = float(np.rad2deg(np.arctan2(nose[1], nose[0])))
        tracking_error = max(tracking_error, float(np.linalg.norm(xy-xy_start-controller.path_position[:2])))
        if write_tick:
            command_speed, _ = course.reference(elapsed)
            for target, samples in plateau_samples.items():
                if abs(command_speed-target) <= .00005:
                    samples.append(actual_speed)
            ball_attitude = Rotation.from_quat(d.qpos[b+3:b+7], scalar_first=True)
            omega = ball_attitude.apply(d.qvel[s+3:s+6])
            if ball.axis_scale is None:
                slip = d.qvel[s:s+2]+d.qpos[b+2]*np.array((-omega[1], omega[0]))
            else:
                slip = d.qvel[s:s+2]+np.cross(omega, trial.floor_arm(ball_attitude))[:2]
            slip_squared += float(slip@slip)
            slip_count += 1
        if elapsed >= course.stop_s:
            if stop_origin is None:
                stop_origin = xy.copy()
            stop_drift = max(stop_drift, float(np.linalg.norm(xy-stop_origin)))
            calm = (np.linalg.norm(d.qvel[s:s+2]) < .02 and abs(heading-course.turn_deg) < 5. and
                    abs(np.rad2deg(d.qvel[5])) < 4.)
            quiet = quiet+SHIELD_DT if calm else 0.
        elif pause_index < len(pauses):
            pause = pauses[pause_index]
            if elapsed >= pause["resume_s"]:
                pause_index += 1
                pause_origin = None
            elif elapsed >= pause["start_s"]:
                if pause_origin is None:
                    pause_origin = xy.copy()
                pause["hold_s"] += SHIELD_DT
                pause["drift_m"] = max(pause["drift_m"], float(np.linalg.norm(xy-pause_origin)))
                calm = (np.linalg.norm(d.qvel[s:s+2]) < .02 and abs(heading-pause["target_heading_deg"]) < 5.
                        and abs(np.rad2deg(d.qvel[5])) < 4.)
                pause["terminal_quiet_s"] = pause["terminal_quiet_s"]+SHIELD_DT if calm else 0.
    report = {
        "mujoco": mujoco.__version__, "ball": asdict(ball), "physics_step_s": dt,
        "duration_s": duration, "hold_s": count*SHIELD_DT, "reason": reason,
        "course_path_m": course.path_m, "turn_count": course.turn_count,
        "target_heading_deg": course.turn_deg,
        "heading_deg": heading, "distance_m": traveled, "signed_forward_m": along,
        "peak_path_error_m": tracking_error, "brake_s": course.brake_s, "stop_s": course.stop_s,
        "terminal_quiet_s": quiet, "stop_drift_m": stop_drift, "max_applied_duty": duty,
        "floor_slip_rms_mps": math.sqrt(slip_squared/max(1, slip_count)),
        "commanded_speeds_mps": list(plateau_samples),
        "measured_median_speeds_mps": [float(np.median(v)) if v else None for v in plateau_samples.values()],
        "injected_accel_bias_mps2": list(accel_bias),
        "estimated_accel_bias_mps2": calibration.accel_bias.tolist(),
        "post_calibration_drift_mps2": list(bias_drift),
        "injected_gyro_bias_rad_s": list(gyro_bias),
        "estimated_gyro_bias_rad_s": measured_gyro_bias.tolist(),
        "calibration_peak_gyro_rad_s": calibration.peak_gyro,
        "imu_noise": noise.report(),
    }
    if ball.axis_scale is not None or any(ball_phase_deg) or any(ball_velocity_xy):
        report["initial_ball_phase_deg"] = list(ball_phase_deg)
        report["initial_ball_velocity_xy_mps"] = list(ball_velocity_xy)
    if placement is not None:
        report["placement_preload"] = placement
    if recover_turns:
        report["turn_recovery_starts_s"] = controller.recovery_starts
    if ribbed_grip is not None:
        report["gym_ball_ribs"] = {
            "latitude_bands": GYM_BALL_RINGS,
            "sliding_friction_variation": rib_grip_variation,
            "initial_axis_tilt_deg": rib_axis_tilt,
        }
    if pauses:
        report["pauses"] = pauses
    if pulses:
        report["sphere_pushes"] = [
            {"start_s": start, "duration_s": width, "force_xy_n": force_xy.tolist()}
            for start, width, force_xy in pulses
        ]
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--turn", choices=("left", "right"), default="left")
    parser.add_argument("--turns", type=int, default=1, help="number of alternating 90 degree turns")
    parser.add_argument("--pause-between-turns", type=float, default=0.,
                        help="seconds of stationary balance between consecutive turns")
    parser.add_argument("--hold-seconds", type=float, default=STOP_WINDOW,
                        help="balance time after the last brake")
    parser.add_argument("--dt", type=float, choices=(.001, .0005), default=.001)
    parser.add_argument("--diameter", type=int, default=INFLATABLE.diameter_mm, help="ball diameter in mm")
    parser.add_argument("--mass", type=float, default=INFLATABLE.mass_kg, help="ball mass in kg")
    parser.add_argument("--ball-axis-scale", type=float, nargs=3, metavar=("X", "Y", "Z"),
                        help="ellipsoid semiaxes relative to the nominal radius")
    parser.add_argument("--ball-phase-deg", type=float, nargs=3, default=(0., 0., 0.),
                        metavar=("X", "Y", "Z"), help="initial ball attitude relative to the robot placement")
    parser.add_argument("--ball-velocity-xy", type=float, nargs=2, default=(0., 0.), metavar=("X", "Y"),
                        help="initial floor-relative ball velocity in m/s")
    parser.add_argument("--contact-time-s", type=float, default=INFLATABLE.contact_time_s)
    parser.add_argument("--contact-damping-ratio", type=float, default=INFLATABLE.contact_damping_ratio)
    parser.add_argument("--rib-grip-variation", type=float, default=0.,
                        help="fractional sliding-grip variation across gym-ball ribs (native MuJoCo)")
    parser.add_argument("--rib-axis-deg", type=float, default=35., help="initial tilt of the rib axis")
    parser.add_argument("--accel-bias", type=float, nargs=3, default=(0., 0., 0.), metavar=("X", "Y", "Z"))
    parser.add_argument("--gyro-bias", type=float, nargs=3, default=(0., 0., 0.), metavar=("X", "Y", "Z"),
                        help="simulate constant body-frame gyroscope offsets in rad/s")
    parser.add_argument("--no-calibration", action="store_true", help="skip the simulated flat-floor IMU calibration")
    parser.add_argument("--no-gyro-calibration", action="store_true", help="retain the accelerometer calibration only")
    parser.add_argument("--imu-noise", type=float, nargs=3, default=(0., 0., 0.), metavar=("TILT", "GYRO", "ACCEL"),
                        help="measurement noise standard deviations in degrees, rad/s and m/s²")
    parser.add_argument("--noise-seed", type=int, default=0, help="seed for the replay IMU noise")
    parser.add_argument("--recover-turns", action="store_true", help="enable recovery turns on the 600 mm sphere")
    parser.add_argument("--sphere-push", type=float, nargs=4, action="append", default=[],
                        metavar=("START", "DURATION", "FX", "FY"),
                        help="simulate a horizontal force pulse on the sphere")
    parser.add_argument("--trace", action="store_true")
    args = parser.parse_args()
    if args.turns < 1:
        parser.error("use at least one turn")
    if not math.isfinite(args.pause_between_turns) or args.pause_between_turns < 0.:
        parser.error("use a finite, nonnegative pause duration")
    if args.pause_between_turns and args.turns < 2:
        parser.error("pauses require at least two turns")
    if not math.isfinite(args.hold_seconds) or args.hold_seconds <= 0.:
        parser.error("use a finite, positive stopped duration")
    if not all(map(math.isfinite, (*args.accel_bias, *args.gyro_bias))):
        parser.error("use finite IMU bias values")
    if args.noise_seed < 0 or not all(math.isfinite(value) and value >= 0. for value in args.imu_noise):
        parser.error("use finite, nonnegative IMU noise standard deviations and seed")
    if args.diameter <= 0 or not math.isfinite(args.mass) or args.mass <= 0.:
        parser.error("use a positive diameter and finite, positive mass")
    if args.ball_axis_scale is not None and not all(math.isfinite(x) and x > 0. for x in args.ball_axis_scale):
        parser.error("use finite, positive ball axis scales")
    if not all(map(math.isfinite, (*args.ball_phase_deg, *args.ball_velocity_xy))):
        parser.error("use a finite ball phase and initial velocity")
    if not 0. <= args.rib_grip_variation < 1. or not math.isfinite(args.rib_axis_deg):
        parser.error("use a rib grip variation in [0, 1) and a finite rib axis tilt")
    if args.recover_turns and args.diameter != 600:
        parser.error("--recover-turns uses the 600 mm calibration")
    for start, width, fx, fy in args.sphere_push:
        if not all(map(math.isfinite, (start, width, fx, fy))) or start < 0. or width <= 0.:
            parser.error("each sphere push needs finite values, a nonnegative start and positive duration")
    contact = dict(contact_time_s=args.contact_time_s, contact_damping_ratio=args.contact_damping_ratio)
    if not all(math.isfinite(value) and value > 0. for value in contact.values()):
        parser.error("use a finite, positive contact time and damping ratio")
    ball_properties = dict(contact, diameter_mm=args.diameter, mass_kg=args.mass,
                           axis_scale=args.ball_axis_scale)
    checkpoint = json.loads(COURSE_CHECKPOINT.read_text())
    turn_deg = 90. if args.turn == "left" else -90.
    course = AlternatingCourse(args.turns, turn_deg) if args.turns > 1 else Course(1.18, turn_deg)
    if args.pause_between_turns:
        course = PausedCourse(course, args.pause_between_turns)
    args.out.mkdir(parents=True, exist_ok=False)
    with (args.out/"trace.jsonl").open("w") if args.trace else nullcontext() as trace:
        result = replay(course, checkpoint, dt=args.dt, accel_bias=args.accel_bias,
                        calibrate=not args.no_calibration, ball_properties=ball_properties, trace=trace,
                        stop_window_s=args.hold_seconds, recover_turns=args.recover_turns,
                        sphere_pushes=args.sphere_push, gyro_bias=args.gyro_bias,
                        calibrate_gyro=not args.no_gyro_calibration, imu_noise=args.imu_noise,
                        noise_seed=args.noise_seed, rib_grip_variation=args.rib_grip_variation,
                        rib_axis_deg=args.rib_axis_deg, ball_phase_deg=args.ball_phase_deg,
                        ball_velocity_xy=args.ball_velocity_xy)
    write_report(args.out/"course.json", result)
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
