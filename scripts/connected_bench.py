"""Replay two Connected peers through a repeatable, shared-airtime fault model."""

from collections import Counter
import heapq
import json
import math
import random
import struct

from openmbot.connected import EVENT, HEADER, STATE, Peer, Telemetry


_DURATION = 12_000_000
_OUTAGE = (4_000_000, 7_000_000)
_OFFSETS = (1_000_000, 1_016_000)
_RATES = (1_000_035, 999_974)


def _clock(peer, time_us):
    return _OFFSETS[peer] + time_us * _RATES[peer] // 1_000_000


def _percentiles(values):
    values = sorted(values)
    if not values:
        raise RuntimeError("no accepted telemetry in the fault model")
    return {f"p{p}": values[math.ceil(p * len(values) / 100) - 1] for p in (50, 95, 99)}


def run(rate, wifi):
    rng = random.Random(901)
    peers = [Telemetry(Peer(lambda: rng.getrandbits(64)), rate) for _ in range(2)]
    jobs = []
    counts = Counter()
    intervals, uncertainties = [], []
    epochs = [set(), set()]
    busy = 0
    order = 0
    maximum_queue = 0
    maximum_radio_bytes = 0
    retired = None
    retired_order = None
    for now in range(0, _DURATION, 1000):
        def reserve(cost):
            nonlocal busy
            start = max(busy, now)
            busy = start + cost
            return busy

        def mirror(packet):
            counts["wifi_packets"] += 1
            counts["wifi_payload_bytes"] += len(packet)
            # A modeled TLS data/ACK airtime charge. This carries no RF or TLS timing claim.
            reserve(3_200)

        def send(source, packet):
            nonlocal order, maximum_queue, maximum_radio_bytes, retired
            if packet is None:
                return
            if retired is None and 3_000_000 < now < _OUTAGE[0] and packet[1] == STATE:
                retired = source, packet
            counts["radio_offered"] += 1
            maximum_radio_bytes = max(maximum_radio_bytes, len(packet) + 16)
            if busy - now > 80_000:
                counts["airtime_backlog_drops"] += 1
                return
            completion = reserve(1200)
            if _OUTAGE[0] <= completion < _OUTAGE[1]:
                counts["disconnected"] += 1
                return
            # Use the same fault environment for matching source/kind/tick opportunities.
            noise = random.Random((source << 32) + (packet[1] << 24) + (now // 1000) + 901)
            if noise.randrange(100) < 11:
                counts["injected_loss"] += 1
                return
            delivery = completion + noise.randint(2_000, 18_000)
            if noise.randrange(100) < 8:
                delivery += 260_000
            order += 1
            heapq.heappush(jobs, (delivery, order, source, packet))
            if noise.randrange(100) < 13:
                counts["duplicate_injections"] += 1
                order += 1
                heapq.heappush(jobs, (delivery + noise.randint(1_000, 70_000), order, source, packet))
            maximum_queue = max(maximum_queue, len(jobs))

        if now == _OUTAGE[1] + 1_100_000:
            if retired is None:
                raise RuntimeError("no pre-outage state available for the replay injection")
            source, packet = retired
            order += 1
            retired_order = order
            heapq.heappush(jobs, (now, order, source, packet))
            counts["retired_session_injections"] += 1

        while jobs and jobs[0][0] <= now:
            _, delivered_order, source, packet = heapq.heappop(jobs)
            destination = 1 - source
            if _OUTAGE[0] <= now < _OUTAGE[1]:
                counts["disconnected"] += 1
                continue
            peer = peers[destination].peer
            reply, update, decision = peer.receive(packet, _clock(destination, now))
            if delivered_order == retired_order and decision != "session":
                raise RuntimeError("retired session changed the receiver's state")
            counts[decision] += 1
            send(destination, reply)
            if decision == "synchronized":
                lower, upper = peer.offset_bounds(_clock(destination, now))
                truth = _clock(source, now) - _clock(destination, now)
                if not lower <= truth <= upper:
                    raise RuntimeError("clock bound excluded the modeled offset")
                uncertainties.append(upper - lower)
            if update is not None:
                kind, _, stamp, _, bounds = update
                capture_us = (stamp - _OFFSETS[source]) * 1_000_000 / _RATES[source]
                receiver_age_us = (now - capture_us) * _RATES[destination] / 1_000_000
                if not bounds[0] - 2 <= receiver_age_us <= bounds[1] + 2:
                    raise RuntimeError("packet age bounds excluded the modeled age")
                if kind == STATE:
                    counts["states"] += 1
                    intervals.append(bounds)
                elif kind == EVENT:
                    counts["events"] += 1
                if now >= _OUTAGE[1]:
                    counts["updates_after_reconnect"] += 1

        for index, sender in enumerate(peers):
            def sample():
                flags = 0x95 if now // 350_000 % 2 else 0x55
                return _clock(index, now), (now // 20_000,) * 4, (480, -12, 12, 1500), (5,) * 4, flags

            for packet in sender.publish(_clock(index, now), sample, mirror if wifi else None):
                send(index, packet)
            epochs[index].add(sender.peer.epoch)

    required = ("injected_loss", "duplicate_injections", "repeated_or_reordered", "stale",
                "disconnected", "states", "events", "updates_after_reconnect", "session")
    if (not all(counts[key] for key in required) or not all(len(used) > 1 for used in epochs)
            or maximum_radio_bytes >= 250):
        raise RuntimeError(f"the deterministic run missed a required fault or recovery: {counts}")
    return {
        "scheduled_rate_hz_per_peer": rate, "wifi_airtime_enabled": wifi, "counters": dict(counts),
        "epochs_per_peer": list(map(len, epochs)), "maximum_in_flight_packets": maximum_queue,
        "maximum_espnow_payload_bytes_with_tag": maximum_radio_bytes,
        "remote_clock_interval_width_us": _percentiles(uncertainties),
        "age_lower_bound_us": _percentiles([value[0] for value in intervals]),
        "age_upper_bound_us": _percentiles([value[1] for value in intervals]),
    }


if __name__ == "__main__":
    print(json.dumps([run(rate, wifi) for rate in (10, 20, 50) for wifi in (False, True)], indent=2))
