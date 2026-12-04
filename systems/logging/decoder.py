#!/usr/bin/env python3
"""Decode datalog.bin written by the Teensy 4.1 logger. Everything is big-endian.

Packet: FEED | system | subsystem | level | timestamp_ms (u32) | len | payload | DEAD
        (bytes on disk: FE ED ... DE AD)
"""
import argparse
import csv
import struct
import sys

START = b"\xFE\xED"
END = b"\xDE\xAD"
HEADER = 10  # START(2), sys, sub, level, ts(4), len

LEVELS = {0x00: "INFO", 0x0F: "WARN", 0xFF: "ERROR"}

# sensors::sensor_status (systems/sensors/SensorStatus.h)
STATUS = {0: "UNINITIALIZED", 1: "NOMINAL", 2: "DEGRADED", 3: "FAILED"}

# (system, subsystem) -> (name, struct format, field names)
# ">" = big-endian; Teensy `int` is 32-bit. Add new sensors here.
# Sensor records end in a 1-byte "status"; logs from before it was added still decode without it.
DECODERS = {
    (0x00, 0x01): ("IMU", ">9fB", ("accelX", "accelY", "accelZ", "gyroX", "gyroY", "gyroZ",
                                   "magX", "magY", "magZ", "status")),
    (0x00, 0x02): ("BARO", ">2fB", ("temp_C", "pressure_Pa", "status")),
    (0x00, 0x04): ("PITOT", ">2fB", ("pressure_Pa", "die_temp_C", "status")),
    (0x00, 0x05): ("SENSOR_TRUST", ">4B", ("fail_threshold", "full_fail_threshold",
                                           "success_threshold_from_degraded",
                                           "success_threshold_from_failed")),
    (0x00, 0x03): ("GPS", ">2d5f4biB", ("latitude", "longitude", "altitude", "gr_speed",
                                        "n_vel", "e_vel", "d_vel",
                                        "utc_day", "utc_hour", "utc_min", "utc_sec", "utc_nanosec",
                                        "status")),
}


def layout(key, plen):
    """(name, fmt, fields) for a payload of plen bytes, or None if unknown or wrong size."""
    entry = DECODERS.get(key)
    if entry is None:
        return None
    name, fmt, fields = entry
    if struct.calcsize(fmt) == plen:
        return entry
    if fields[-1] == "status" and struct.calcsize(fmt[:-1]) == plen:  # pre-status log
        return name, fmt[:-1], fields[:-1]
    return None


def parse(data: bytes, allow_unknown: bool = False):
    """Yield (packet_dict, None) for good packets and (None, skipped_bytes) for resyncs."""
    i, n = 0, len(data)
    while i < n:
        if data[i:i + 2] != START:
            j = data.find(START, i + 1) if i + 1 < n else -1
            if j < 0:
                yield None, n - i
                return
            yield None, j - i
            i = j

        if i + HEADER + len(END) > n:  # too short for even an empty packet (truncated tail)
            yield None, n - i
            return

        system, sub, level = data[i + 2], data[i + 3], data[i + 4]
        (ts,) = struct.unpack_from(">I", data, i + 5)
        plen = data[i + 9]
        end = i + HEADER + plen

        valid = end + len(END) <= n and data[end:end + len(END)] == END
        if valid and not allow_unknown:
            # known sensor with the expected payload size, else treat as a false start
            valid = layout((system, sub), plen) is not None
        if not valid:
            yield None, 1  # false start inside data, corruption, or truncation: skip 1 byte
            i += 1
            continue

        yield {
            "system": system, "sub": sub, "level": level, "ts": ts,
            "payload": data[i + HEADER:end],
        }, None
        i = end + len(END)


def decode_payload(pkt):
    key = (pkt["system"], pkt["sub"])
    entry = layout(key, len(pkt["payload"]))
    if not entry:
        if key not in DECODERS:
            return f"UNKNOWN_{key[0]:02X}_{key[1]:02X}", {"raw": pkt["payload"].hex()}
        return DECODERS[key][0], {"raw": pkt["payload"].hex(), "error": "size mismatch"}
    name, fmt, fields = entry
    out = dict(zip(fields, struct.unpack(fmt, pkt["payload"])))
    if "status" in out:
        out["status"] = STATUS.get(out["status"], f"0x{out['status']:02X}")
    return name, out


def write_csvs(out_prefix, rows):
    base = out_prefix[:-4] if out_prefix.lower().endswith(".csv") else out_prefix
    schema = {name: fields for name, _, fields in DECODERS.values()}
    grouped = {}
    unknown_rows = []

    for ts, name, lvl, fields in rows:
        if name not in schema or "error" in fields:
            unknown_rows.append((ts, lvl, name, fields["raw"]))
        else:
            grouped.setdefault(name, []).append((ts, lvl, fields))

    written = []
    for name, sensor_rows in grouped.items():
        path = f"{base}_{name}.csv"
        cols = schema[name]
        with open(path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["timestamp_ms", "level", *cols])
            for ts, lvl, fields in sensor_rows:
                w.writerow([ts, lvl, *(fields.get(c, "") for c in cols)])
        written.append((path, len(sensor_rows)))

    if unknown_rows:
        path = f"{base}_UNKNOWN.csv"
        with open(path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["timestamp_ms", "level", "name", "raw"])
            w.writerows(unknown_rows)
        written.append((path, len(unknown_rows)))

    return written


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("file", help="datalog.bin")
    ap.add_argument("--csv", metavar="OUT",
                    help="write per-sensor CSVs (OUT_<SENSOR>.csv) instead of printing")
    ap.add_argument("--allow-unknown", action="store_true",
                    help="accept packets from sensors not listed in DECODERS (raw hex output)")
    args = ap.parse_args()

    with open(args.file, "rb") as f:
        data = f.read()
    rows, good, skipped = [], 0, 0

    for pkt, skip in parse(data, args.allow_unknown):
        if pkt is None:
            skipped += skip
            continue
        good += 1
        name, fields = decode_payload(pkt)
        rows.append((pkt["ts"], name, LEVELS.get(pkt["level"], f"0x{pkt['level']:02X}"), fields))

    if args.csv:
        for path, count in write_csvs(args.csv, rows):
            print(f"wrote {path} ({count} rows)", file=sys.stderr)
    else:
        for ts, name, lvl, fields in rows:
            print(f"{ts:>10} ms  {name:<6} {lvl:<5} {fields}")

    print(f"\n{good} packets decoded, {skipped} bytes skipped", file=sys.stderr)


if __name__ == "__main__":
    main()