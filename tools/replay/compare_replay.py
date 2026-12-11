#!/usr/bin/env python3
"""Checks that a replayed log matches the original: every ReplayOutputs/<key> value must equal
RealOutputs/<key> at the same timestamp.

Usage: compare_replay.py <replay_log_sim.wpilog>
Exit code 0 when everything matches, 1 otherwise. Needs nothing but Python 3.
"""
import struct
import sys
from collections import defaultdict

REAL_PREFIX = "RealOutputs/"
REPLAY_PREFIX = "ReplayOutputs/"
NOT_DETERMINISTIC_KEYS = ("LoggedRobot/", "Logger/", "Console")
DOUBLE_TOLERANCE = 1e-9
POSE_KEY = "Odometry/Robot"


def read_wpilog(path):
    """Returns {entry name: (type, [(timestamp_us, payload bytes), ...])}."""
    with open(path, "rb") as log_file:
        data = log_file.read()
    if data[:6] != b"WPILOG":
        raise ValueError(f"{path} is not a WPILOG file")
    extra_header_length = struct.unpack_from("<I", data, 8)[0]
    offset = 12 + extra_header_length
    entries = {}
    records = defaultdict(list)
    while offset < len(data):
        lengths = data[offset]
        id_length = (lengths & 0x3) + 1
        size_length = ((lengths >> 2) & 0x3) + 1
        time_length = ((lengths >> 4) & 0x7) + 1
        offset += 1
        if offset + id_length + size_length + time_length > len(data):
            break
        entry = int.from_bytes(data[offset : offset + id_length], "little")
        offset += id_length
        size = int.from_bytes(data[offset : offset + size_length], "little")
        offset += size_length
        timestamp = int.from_bytes(data[offset : offset + time_length], "little")
        offset += time_length
        payload = data[offset : offset + size]
        offset += size
        if len(payload) < size:
            break
        if entry == 0:
            read_control_record(payload, entries)
        elif entry in entries:
            records[entry].append((timestamp, payload))
    return {name: (kind, records[entry]) for entry, (name, kind) in entries.items()}


def read_control_record(payload, entries):
    if payload[0] != 0:
        return
    entry = struct.unpack_from("<I", payload, 1)[0]
    name_length = struct.unpack_from("<I", payload, 5)[0]
    name = payload[9 : 9 + name_length].decode()
    type_offset = 9 + name_length
    type_length = struct.unpack_from("<I", payload, type_offset)[0]
    kind = payload[type_offset + 4 : type_offset + 4 + type_length].decode()
    entries[entry] = (name.lstrip("/"), kind)


def values_match(kind, first, second):
    if first == second:
        return True
    is_double_based = kind.startswith(("double", "struct:")) and len(first) == len(second)
    if not is_double_based or len(first) % 8 != 0:
        return False
    count = len(first) // 8
    first_values = struct.unpack(f"<{count}d", first)
    second_values = struct.unpack(f"<{count}d", second)
    return all(abs(a - b) <= DOUBLE_TOLERANCE for a, b in zip(first_values, second_values))


def compare_key(kind, real_records, replay_records):
    """Returns (values compared, values that differ) over timestamps both logs have."""
    real_by_time = dict(real_records)
    compared = mismatched = 0
    for timestamp, replay_value in replay_records:
        if timestamp not in real_by_time:
            continue
        compared += 1
        if not values_match(kind, real_by_time[timestamp], replay_value):
            mismatched += 1
    return compared, mismatched


def describe_motion(log):
    kind, records = log.get(REAL_PREFIX + POSE_KEY, (None, []))
    if kind != "struct:Pose2d" or not records:
        return "no pose logged"
    start = struct.unpack("<3d", records[0][1])
    end = struct.unpack("<3d", records[-1][1])
    return (
        f"pose went from ({start[0]:.2f}, {start[1]:.2f}) to ({end[0]:.2f}, {end[1]:.2f}) m, "
        f"{len(records)} samples"
    )


def main(path):
    log = read_wpilog(path)
    replay_keys = sorted(
        name[len(REPLAY_PREFIX) :]
        for name in log
        if name.startswith(REPLAY_PREFIX) and not name[len(REPLAY_PREFIX) :].startswith(NOT_DETERMINISTIC_KEYS)
    )
    if not replay_keys:
        print("FAIL: no ReplayOutputs in the log - did replay run?")
        return 1

    failures = 0
    total_compared = 0
    for key in replay_keys:
        real_name = REAL_PREFIX + key
        if real_name not in log:
            continue
        kind, replay_records = log[REPLAY_PREFIX + key]
        compared, mismatched = compare_key(kind, log[real_name][1], replay_records)
        total_compared += compared
        if mismatched:
            failures += 1
            print(f"MISMATCH {key}: {mismatched} of {compared} values differ")

    print(describe_motion(log))
    print(f"{len(replay_keys)} outputs, {total_compared} values compared, {failures} outputs differ")
    if total_compared == 0:
        print("FAIL: nothing was compared")
        return 1
    print("PASS: replay matches the original" if failures == 0 else "FAIL: replay differs")
    return 0 if failures == 0 else 1


if __name__ == "__main__":
    if len(sys.argv) != 2:
        print(__doc__)
        sys.exit(2)
    sys.exit(main(sys.argv[1]))
