"""Host decoding of the robot's power-state model (docs/POWER.md "Power state").

The firmware derives one authoritative state from the shield getters, the chassis-rail ADC, the battery voltage and
its trend, module presence and USB Link traffic, and sends it as OPENMBOT_POWER (MAVLink id 42220). `decode` turns
that message into a plain dict (the same keys as `native_core.power_state()` where the data exists on both sides).
The meaning of shield getters 119/120/121/123 is tentative, so `raw` carries them unchanged.
"""

OPERATING_STATES = ("unknown", "usb_only_chassis_off", "on_battery", "on_usb_charging", "on_usb_full",
                    "battery_low", "battery_critical", "shield_fault")
SUPPLIES = ("unknown", "battery", "usb_charging", "usb_full")
CHASSIS = ("unknown", "on", "off")
USB = ("none", "power_only", "host_active", "unknown")
LEVELS = ("unknown", "full", "ok", "low", "critical")
EVIDENCE_BITS = ("gpio33", "g117", "g118", "modules", "g119", "g120", "battery_fresh", "voltage_rising",
                 "voltage_falling", "voltage_above_4v2", "running_on_usb", "usb_link", "shield_fault")
CONFLICT_CHARGE = 1 << 16
GETTER_NAMES = ("g117", "g118", "g119", "g120", "g121", "g123_0", "g123_1", "g123_2")
USB_LABELS = {"none": "no USB", "power_only": "USB power (charger or idle computer)",
              "host_active": "USB + computer (Link active)", "unknown": "USB unknown"}


def _name(table, index):
    return table[index] if 0 <= index < len(table) else str(index)


def bit_names(mask):
    names = [name for bit, name in enumerate(EVIDENCE_BITS) if mask & (1 << bit)]
    if mask & CONFLICT_CHARGE:
        names.append("charge_conflict")
    return names


def decode(message):
    """OPENMBOT_POWER message -> dict (None for values the robot marked unknown)."""
    raw = {}
    for bit, (name, value) in enumerate(zip(GETTER_NAMES, message.getter_raw)):
        raw[name] = int(value) if message.getter_mask & (1 << bit) else None
    battery_mv = None if message.battery_mv == 0xFFFF else int(message.battery_mv)
    return {
        "operating_state": _name(OPERATING_STATES, message.operating_state),
        "supply": _name(SUPPLIES, message.supply),
        "chassis": _name(CHASSIS, message.chassis),
        "usb": _name(USB, message.usb),
        "battery_level": _name(LEVELS, message.battery_level),
        "battery_mv": battery_mv,
        "battery_v": None if battery_mv is None else battery_mv / 1000.0,
        "battery_percent": None if message.battery_percent == 255 else int(message.battery_percent),
        "trend_mv_min": int(message.trend_mv_min) if message.flags & 2 else None,
        "charging": message.supply == 2,
        "chassis_off": message.chassis == 2,
        "chassis_conflict": bool(message.flags & 1),
        "motion_block": "chassis_off" if message.flags & 4 else "battery_critical" if message.flags & 8 else None,
        "confidence": int(message.confidence),
        "evidence": int(message.evidence),
        "evidence_names": bit_names(message.evidence),
        "conflicts": int(message.conflicts),
        "conflict_names": bit_names(message.conflicts),
        "since_ms": int(message.since_ms),
        "chassis_mv": None if message.chassis_mv < 0 else int(message.chassis_mv),
        "usb_link_age_s": None if message.usb_link_age_s == 0xFFFF else int(message.usb_link_age_s),
        "raw": raw,
        "time_boot_ms": int(message.time_boot_ms),
    }


def usb_label(power):
    return USB_LABELS.get(power.get("usb"), str(power.get("usb")))


def summary(power):
    """One line for humans (power_watch.py, logs)."""
    v = power["battery_v"]
    battery = "battery --" if v is None else f"battery {v:.3f} V"
    if power["battery_percent"] is not None:
        battery += f" {power['battery_percent']}%"
    if power["trend_mv_min"] is not None:
        battery += f" {power['trend_mv_min']:+d} mV/min"
    return (f"{power['operating_state']}: chassis {power['chassis']}, supply {power['supply']}, "
            f"{usb_label(power)}, {battery} ({power['battery_level']}), confidence {power['confidence']}%")
