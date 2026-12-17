"""Measure batched MJX rollouts against the native detailed stock MuJoCo model."""

import argparse
import json
from pathlib import Path
from time import perf_counter

import jax
import jax.numpy as jnp
import mujoco
from mujoco import mjx
import numpy as np

from sim.mujoco.flip_env import PHYSICS_DT, STEPS_PER_ACTION
from sim.mujoco.locomotion import BOTH_TIRES, CHASSIS, FeedbackReplay, Locomotion, generate_capture_corpus


HOLD_TOLERANCE_S = .050
PITCH_TOLERANCE_DEG = 2.
STRIKE_TOLERANCE_S = .010
FIXTURE = Path(__file__).resolve().parents[2] / "docs/evidence/2026-12-17/stock-contact.json"
CASES = ("upright_coast", "upright_feedback", "capture", "flip_strike")


def fixture(env, writes):
    """Reuse exact native starts and 50 Hz actions, including a loaded motor delay ring."""
    capture = generate_capture_corpus(env, seed=261, count=1)[0]
    starts, commands, reference = [], [], []
    flip = json.loads(FIXTURE.read_text())["policies"]["flip"]["replay_settings"]
    flip_knots = flip["duty_knots"]
    for name in CASES:
        env.reset(snapshot=capture if name == "capture" else None)
        drive = env.drive
        motor = tuple(np.copy(getattr(drive, key)) for key in ("commands", "tick_ms", "duty", "voltage"))
        starts.append((mjx.put_data(env.model, env.data, impl="jax"), motor))
        feedback = FeedbackReplay()
        actions, samples = [], []
        for write in range(writes):
            if name == "upright_feedback":
                action = feedback(env)
            elif name == "capture":
                action = (.12, .12)
            elif name == "flip_strike":
                action = flip_knots[write * len(flip_knots) // flip["horizon"]]
            else:
                action = (0., 0.)
            action = np.asarray(action)
            actions.append(np.clip(action, -drive.duty_limit, drive.duty_limit))
            env.step(actions[-1], samples.append, stop_on_failure=False)
        commands.append(actions)
        reference.append((name, samples))
    return starts, np.asarray(commands), reference


def make_rollout(env, model):
    """Run the raw-duty shield delay, voltage and torque model inside the 1 kHz scan."""
    drive = env.drive
    plant = drive.plant
    delay = jnp.array(drive.delay)
    low = jnp.array(drive.low_fraction)
    high = jnp.array(drive.high_fraction)
    lag = jnp.array(drive.lag)
    sides = jnp.arange(2)
    floor = env.floor
    support = jnp.array(env.support_geom)
    wheel_start, wheel_stop = env.wheel_qvel.start, env.wheel_qvel.stop

    def contact_mask(contact):
        geom1, geom2 = contact.geom.T
        moving = jnp.where(geom1 == floor, geom2, geom1)
        active = (contact.dist <= 0.) & ((geom1 == floor) | (geom2 == floor))
        return jnp.bitwise_or.reduce(jnp.where(active, support[moving], 0))

    def rollout(start, actions):
        def write(carry, target):
            def tick(carry, _):
                data, commands, ms, duty, voltage = carry
                index = ms % commands.shape[0]
                commands = commands.at[index].set(target)
                requested = commands[(index - delay) % commands.shape[0], sides]
                duty = duty + jnp.clip(requested - duty, -.05, .05)
                fraction = jnp.abs(duty)
                normalized = low*jnp.minimum(fraction, .23) + high*jnp.maximum(fraction-.23, 0)
                voltage = voltage + lag*(jnp.copysign(normalized, duty) - voltage)
                rate = data.qvel[wheel_start:wheel_stop]
                torque = plant.stall_torque_nm * (voltage - rate/drive.free_speed)
                limit = jnp.where(torque*rate < 0, plant.brake_torque_nm, plant.stall_torque_nm)
                torque = jnp.clip(torque, -limit, limit)
                coasting = duty == 0
                voltage = jnp.where(coasting, 0., voltage)
                torque = jnp.where(coasting, jnp.clip(-plant.coast_damping * rate,
                                                     -plant.brake_torque_nm, plant.brake_torque_nm), torque)
                data = mjx.step(model, data.replace(ctrl=torque))

                # step carries contacts at the pose before integration, and qpos after it.
                mask = contact_mask(data._impl.contact)
                w, x, y, z = data.qpos[3:7]
                pitch = jnp.rad2deg(jnp.arctan2(2*(x*z-w*y), 1-2*(x*x+y*y)))
                return (data, commands, ms + 1, duty, voltage), (mask, pitch, data.qpos[:2], torque)

            return jax.lax.scan(tick, carry, None, length=STEPS_PER_ACTION)

        data, motor = start
        (end, *_), trace = jax.lax.scan(write, (data, *motor), actions)
        # Match the native scorer's post-integration contacts at each tick by
        # using the next tick's contacts and querying the final pose once.
        final = mjx.collision(model, mjx.kinematics(model, end))
        masks, pitch, xy, torque = jax.tree.map(lambda x: x.reshape((-1,) + x.shape[2:]), trace)
        return jnp.concatenate((masks[1:], contact_mask(final._impl.contact)[None])), pitch, xy, torque

    return jax.jit(jax.vmap(rollout))


def longest_hold(contacts):
    current = longest = 0
    for mask in contacts:
        current = current + 1 if mask == BOTH_TIRES else 0
        longest = max(longest, current)
    return longest * PHYSICS_DT


def first_strike(contacts):
    return next((tick * PHYSICS_DT for tick, mask in enumerate(contacts, 1)
                 if mask & CHASSIS), None)


def compare(trace, reference):
    results = []
    for index, (name, samples) in enumerate(reference):
        masks, pitch, xy, torque = (np.asarray(field[index]) for field in trace)
        cpu_masks = np.array([row["contact_mask"] for row in samples])
        w, x, y, z = np.asarray([row["quaternion_wxyz"] for row in samples]).T
        cpu_pitch = np.rad2deg(np.arctan2(2*(x*z-w*y), 1-2*(x*x+y*y)))
        cpu_strike, strike = first_strike(cpu_masks), first_strike(masks)
        strike_matches = (cpu_strike is None and strike is None
                          or cpu_strike is not None and strike is not None
                          and abs(cpu_strike - strike) <= STRIKE_TOLERANCE_S)
        cpu_hold, hold = longest_hold(cpu_masks), longest_hold(masks)
        peak_delta = abs(float(np.max(cpu_pitch) - np.max(pitch)))
        error = float(np.linalg.norm(xy[-1] - samples[-1]["position_m"][:2]))
        results.append({
            "case": name,
            "cpu_longest_support_s": cpu_hold, "mjx_longest_support_s": hold,
            "cpu_first_strike_s": cpu_strike, "mjx_first_strike_s": strike,
            "peak_pitch_difference_deg": peak_delta, "final_planar_error_m": error,
            "contact_mask_match_fraction": float(np.mean(masks == cpu_masks)),
            "maximum_torque_difference_nm": float(np.max(np.abs(
                torque - [row["torque_nm"] for row in samples]))),
            "coarse_check_passed": bool(abs(cpu_hold - hold) <= HOLD_TOLERANCE_S
                           and peak_delta <= PITCH_TOLERANCE_DEG and strike_matches),
        })
    return results


def benchmark(batch_sizes, repeats, writes, path):
    env = Locomotion(horizon=150)
    model = mjx.put_model(env.model, impl="jax")
    starts, commands, reference = fixture(env, writes)
    starts = jax.tree.map(lambda *arrays: jnp.stack(arrays), *starts)
    rollout = make_rollout(env, model)
    results, parity = [], None
    for count in batch_sizes:
        ids = np.arange(count) % len(commands)
        initial = jax.tree.map(lambda array: array[ids], starts)
        actions = jax.device_put(commands[ids])
        before_compile = perf_counter()
        executable = rollout.lower(initial, actions).compile()
        compile_s = perf_counter() - before_compile
        trace = jax.block_until_ready(executable(initial, actions))
        times = []
        for _ in range(repeats):
            before = perf_counter()
            jax.block_until_ready(executable(initial, actions))
            times.append(perf_counter() - before)
        seconds = float(np.median(times))
        row = {"worlds": count, "compile_s": compile_s, "median_rollout_s": seconds,
               "policy_transitions_per_s": count * actions.shape[1] / seconds,
               "physics_steps_per_s": count * actions.shape[1] * STEPS_PER_ACTION / seconds}
        results.append(row)
        print(json.dumps(row), flush=True)
        if parity is None and count >= len(commands):
            parity = compare(trace, reference)
            print(json.dumps(parity), flush=True)
    report = {
        "backend": jax.default_backend(), "devices": [str(device) for device in jax.devices()],
        "jax": jax.__version__, "mujoco": mujoco.__version__, "writes_per_world": writes,
        "replay_comparison": parity,
        "coarse_replay_checks_passed": bool(parity and all(row["coarse_check_passed"] for row in parity)),
        "criteria": {"support_difference_s": HOLD_TOLERANCE_S, "peak_pitch_difference_deg": PITCH_TOLERANCE_DEG,
                     "strike_difference_s": STRIKE_TOLERANCE_S},
        "results": results,
    }
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--batch-sizes", type=int, nargs="+", default=(4, 32, 128))
    parser.add_argument("--repeats", type=int, default=3)
    parser.add_argument("--writes", type=int, default=100, help="Control writes per world, up to 160")
    parser.add_argument("--require-gpu", action="store_true")
    args = parser.parse_args()
    if args.repeats < 1 or min(args.batch_sizes) < len(CASES):
        parser.error(f"Use positive repeats and at least {len(CASES)} worlds per batch")
    if not 1 <= args.writes <= 160:
        parser.error("Use between 1 and 160 control writes")
    if args.require_gpu and jax.default_backend() not in ("gpu", "rocm", "cuda"):
        parser.error(f"Expected a GPU backend, found {jax.default_backend()}")
    benchmark(args.batch_sizes, args.repeats, args.writes, args.out)


if __name__ == "__main__":
    main()
