"""JAX raw-duty motor dynamics for a train of regular 50 Hz writes."""

import jax.numpy as jnp


def raw_tick(drive):
    """Match ShieldDrive.advance while a writer keeps the 150 ms lease fresh."""
    plant = drive.plant
    delay = jnp.asarray(drive.delay)
    low = jnp.asarray(drive.low_fraction)
    high = jnp.asarray(drive.high_fraction)
    lag = jnp.asarray(drive.lag)
    sides = jnp.arange(2)

    def advance(motor, target, rate):
        ring, ms, duty, voltage = motor
        index = ms % ring.shape[0]
        ring = ring.at[index].set(target)
        request = ring[(index - delay) % ring.shape[0], sides]
        duty = duty + jnp.clip(request - duty, -.05, .05)
        fraction = jnp.abs(duty)
        normalized = low*jnp.minimum(fraction, .23) + high*jnp.maximum(fraction-.23, 0)
        voltage = voltage + lag*(jnp.copysign(normalized, duty) - voltage)
        torque = plant.stall_torque_nm * (voltage - rate/drive.free_speed)
        limit = jnp.where(torque*rate < 0, plant.brake_torque_nm, plant.stall_torque_nm)
        torque = jnp.clip(torque, -limit, limit)
        coasting = duty == 0
        voltage = jnp.where(coasting, 0., voltage)
        torque = jnp.where(coasting, jnp.clip(-plant.coast_damping * rate,
                                             -plant.brake_torque_nm, plant.brake_torque_nm), torque)
        return (ring, ms + 1, duty, voltage), torque

    return advance


def snapshot(drive):
    return tuple(jnp.asarray(getattr(drive, key)) for key in ("commands", "tick_ms", "duty", "voltage"))
