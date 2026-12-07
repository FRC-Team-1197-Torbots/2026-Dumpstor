#!/usr/bin/env python3
"""Offline AI/Analytics Power, Battery, Stall, CAN & Control Log Analyzer.

Parses WPILib 2027 `.wpilog` binary logs (and structured JSON/JSONL telemetry exports)
to pinpoint brownout causes, bad batteries / high-resistance wiring, mechanical bindings,
PID/FF inefficiencies, and CAN bus issues after every match or practice session.

Standard-library only (Python 3.10+). Zero external pip dependencies required.
"""

from __future__ import annotations

import argparse
import dataclasses
import json
import math
import os
import struct
import sys
from collections import defaultdict
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, Iterable, List, Optional, Tuple


# ---------------------------------------------------------------------------
# WPILib .wpilog (v1.0+) binary reader
# ---------------------------------------------------------------------------

CONTROL_START = 0
CONTROL_FINISH = 1
CONTROL_SET_METADATA = 2


@dataclass
class WpilogEntryMeta:
    entry_id: int
    name: str
    type_name: str
    metadata: str


def _decode_string(buf: bytes, offset: int) -> Tuple[str, int]:
    (length,) = struct.unpack_from("<I", buf, offset)
    offset += 4
    text = buf[offset : offset + length].decode("utf-8", errors="replace")
    return text, offset + length


def _decode_value(type_name: str, payload: bytes) -> Any:
    if type_name == "double" and len(payload) == 8:
        return struct.unpack("<d", payload)[0]
    if type_name == "float" and len(payload) == 4:
        return struct.unpack("<f", payload)[0]
    if type_name == "int64" and len(payload) == 8:
        return struct.unpack("<q", payload)[0]
    if type_name == "boolean" and len(payload) >= 1:
        return payload[0] != 0
    if type_name == "string":
        return payload.decode("utf-8", errors="replace")
    if type_name == "double[]" and len(payload) % 8 == 0:
        count = len(payload) // 8
        return list(struct.unpack(f"<{count}d", payload))
    if type_name == "float[]" and len(payload) % 4 == 0:
        count = len(payload) // 4
        return list(struct.unpack(f"<{count}f", payload))
    if type_name == "int64[]" and len(payload) % 8 == 0:
        count = len(payload) // 8
        return list(struct.unpack(f"<{count}q", payload))
    if type_name == "boolean[]":
        return [b != 0 for b in payload]
    if type_name == "string[]" and len(payload) >= 4:
        (count,) = struct.unpack_from("<I", payload, 0)
        pos = 4
        out: List[str] = []
        for _ in range(count):
            if pos + 4 > len(payload):
                break
            s, pos = _decode_string(payload, pos)
            out.append(s)
        return out
    return None


def read_wpilog(path: Path) -> Dict[str, List[Tuple[float, Any]]]:
    """Reads a WPILib `.wpilog` file into `{topic_name: [(timestamp_s, value), ...]}`."""
    data = path.read_bytes()
    if len(data) < 12 or data[:6] != b"WPILOG":
        raise ValueError(f"Not a valid WPILOG file: {path}")

    (version, extra_len) = struct.unpack_from("<HI", data, 6)
    if version < 0x0100:
        raise ValueError(f"Unsupported WPILOG version 0x{version:04x} in {path}")

    pos = 12 + extra_len
    entries: Dict[int, WpilogEntryMeta] = {}
    series: Dict[str, List[Tuple[float, Any]]] = defaultdict(list)

    n = len(data)
    while pos < n:
        len_byte = data[pos]
        entry_len = (len_byte & 0x3) + 1
        size_len = ((len_byte >> 2) & 0x3) + 1
        ts_len = ((len_byte >> 4) & 0x7) + 1
        header_len = 1 + entry_len + size_len + ts_len
        if pos + header_len > n:
            break

        p = pos + 1
        entry_id = int.from_bytes(data[p : p + entry_len], "little")
        p += entry_len
        size = int.from_bytes(data[p : p + size_len], "little")
        p += size_len
        ts_us = int.from_bytes(data[p : p + ts_len], "little")
        p += ts_len

        if p + size > n:
            break  # Gracefully stop on incomplete trailing record

        payload = data[p : p + size]
        pos = p + size

        if entry_id == 0:
            if not payload:
                continue
            ctrl = payload[0]
            if ctrl == CONTROL_START and len(payload) >= 17:
                (target_id,) = struct.unpack_from("<I", payload, 1)
                off = 5
                name, off = _decode_string(payload, off)
                type_name, off = _decode_string(payload, off)
                metadata, _ = _decode_string(payload, off)
                entries[target_id] = WpilogEntryMeta(target_id, name, type_name, metadata)
            elif ctrl == CONTROL_SET_METADATA and len(payload) >= 9:
                (target_id,) = struct.unpack_from("<I", payload, 1)
                metadata, _ = _decode_string(payload, 5)
                if target_id in entries:
                    entries[target_id].metadata = metadata
        else:
            meta = entries.get(entry_id)
            if meta is None:
                continue
            val = _decode_value(meta.type_name, payload)
            if val is not None:
                series[meta.name].append((ts_us * 1e-6, val))

    return dict(series)


def read_json_log(path: Path) -> Dict[str, List[Tuple[float, Any]]]:
    """Reads structured JSON (`{topic: [[t, v], ...]}`) or JSONL (`{"t": ..., "name": ..., "value": ...}`)."""
    text = path.read_text(encoding="utf-8").strip()
    if not text:
        return {}
    series: Dict[str, List[Tuple[float, Any]]] = defaultdict(list)
    if text.startswith("{") and "\n" not in text.lstrip():
        obj = json.loads(text)
        if "series" in obj and isinstance(obj["series"], dict):
            obj = obj["series"]
        for k, pts in obj.items():
            for t, v in pts:
                series[k].append((float(t), v))
        return dict(series)

    # Try full JSON first, fallback to JSONL
    try:
        obj = json.loads(text)
        if isinstance(obj, dict):
            src = obj.get("series", obj)
            for k, pts in src.items():
                if isinstance(pts, list):
                    for pt in pts:
                        if isinstance(pt, (list, tuple)) and len(pt) >= 2:
                            series[k].append((float(pt[0]), pt[1]))
            return dict(series)
    except json.JSONDecodeError:
        pass

    for line in text.splitlines():
        line = line.strip()
        if not line:
            continue
        rec = json.loads(line)
        t = float(rec["t"])
        if "values" in rec and isinstance(rec["values"], dict):
            for k, v in rec["values"].items():
                series[k].append((t, v))
        elif "name" in rec and "value" in rec:
            series[str(rec["name"])].append((t, rec["value"]))
    return dict(series)


def write_wpilog(path: Path, typed_series: Dict[str, Tuple[str, List[Tuple[float, Any]]]]) -> None:
    """Minimal WPILOG v1.0 writer used for synthetic testing and log export."""
    chunks: List[bytes] = [b"WPILOG", struct.pack("<HI", 0x0100, 0)]

    def pack_record(entry_id: int, ts_us: int, payload: bytes) -> bytes:
        eid_bytes = entry_id.to_bytes(max(1, (entry_id.bit_length() + 7) // 8), "little")
        sz = len(payload)
        sz_bytes = sz.to_bytes(max(1, (sz.bit_length() + 7) // 8), "little")
        ts_val = max(0, ts_us)
        ts_bytes = ts_val.to_bytes(max(1, (ts_val.bit_length() + 7) // 8), "little")
        lenbyte = ((len(eid_bytes) - 1) & 0x3) | (((len(sz_bytes) - 1) & 0x3) << 2) | (((len(ts_bytes) - 1) & 0x7) << 4)
        return bytes([lenbyte]) + eid_bytes + sz_bytes + ts_bytes + payload

    def enc_str(s: str) -> bytes:
        b = s.encode("utf-8")
        return struct.pack("<I", len(b)) + b

    name_to_id: Dict[str, int] = {}
    all_events: List[Tuple[int, int, str, Any]] = []
    for idx, (name, (type_name, pts)) in enumerate(typed_series.items(), start=1):
        name_to_id[name] = idx
        start_payload = bytes([CONTROL_START]) + struct.pack("<I", idx) + enc_str(name) + enc_str(type_name) + enc_str("{}")
        chunks.append(pack_record(0, 0, start_payload))
        for t_s, val in pts:
            all_events.append((int(round(t_s * 1e6)), idx, type_name, val))

    all_events.sort(key=lambda x: x[0])
    for ts_us, idx, type_name, val in all_events:
        if type_name == "double":
            payload = struct.pack("<d", float(val))
        elif type_name == "int64":
            payload = struct.pack("<q", int(val))
        elif type_name == "boolean":
            payload = bytes([1 if val else 0])
        elif type_name == "string":
            payload = str(val).encode("utf-8")
        else:
            continue
        chunks.append(pack_record(idx, ts_us, payload))

    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(b"".join(chunks))


# ---------------------------------------------------------------------------
# Signal normalization & time-grid resampling helpers
# ---------------------------------------------------------------------------

def _normalize_series(raw: Dict[str, List[Tuple[float, Any]]]) -> Dict[str, List[Tuple[float, Any]]]:
    """Normalizes NT:/Telemetry/... or /Telemetry/... prefixes into canonical paths,
    preferring direct DataLog series if both exist for the same path.
    """
    direct: Dict[str, List[Tuple[float, Any]]] = {}
    nt: Dict[str, List[Tuple[float, Any]]] = {}

    for key, pts in raw.items():
        clean_pts = sorted(pts, key=lambda p: p[0])
        if key.startswith("NT:/Telemetry/"):
            canon = key[len("NT:/Telemetry/"):]
            nt[canon] = clean_pts
        elif key.startswith("/Telemetry/"):
            canon = key[len("/Telemetry/"):]
            nt[canon] = clean_pts
        elif key.startswith("NT:/"):
            canon = key[len("NT:/"):]
            nt[canon] = clean_pts
        else:
            canon = key.lstrip("/")
            direct[canon] = clean_pts

    merged = dict(nt)
    merged.update(direct)
    return merged


def _sample_zoh(pts: List[Tuple[float, Any]], timestamps: List[float], default: Any = 0.0) -> List[Any]:
    """Zero-order hold sampling of `pts` onto `timestamps`."""
    if not pts:
        return [default] * len(timestamps)
    out: List[Any] = []
    idx = 0
    n = len(pts)
    cur = pts[0][1]
    for t in timestamps:
        while idx < n and pts[idx][0] <= t + 1e-9:
            cur = pts[idx][1]
            idx += 1
        out.append(cur)
    return out


def _percentile(vals: List[float], p: float) -> float:
    if not vals:
        return 0.0
    s = sorted(vals)
    k = (len(s) - 1) * p
    lo = int(math.floor(k))
    hi = min(len(s) - 1, lo + 1)
    frac = k - lo
    return s[lo] * (1.0 - frac) + s[hi] * frac


# ---------------------------------------------------------------------------
# Core AI / Physics Analysis Engine
# ---------------------------------------------------------------------------

@dataclass
class BatteryHealthReport:
    open_circuit_voltage_v: float
    internal_resistance_mohms: float
    r_squared: float
    sample_count: int
    predicted_voltage_at_100a_v: float
    max_safe_current_before_brownout_a: float
    grade: str
    diagnosis: str


@dataclass
class BrownoutEventReport:
    event_type: str  # BROWNOUT or SEVERE_SAG
    start_time_s: float
    end_time_s: float
    duration_s: float
    min_voltage_v: float
    peak_total_current_a: float
    top_subsystems: List[Dict[str, Any]]
    top_motors: List[Dict[str, Any]]
    stalled_motors_during_window: List[str]


@dataclass
class MotorAnalysisReport:
    motor_key: str
    subsystem: str
    motor: str
    peak_supply_a: float
    avg_supply_a: float
    peak_stator_a: float
    rms_stator_a: float
    i2t_a2s: float
    max_temp_c: float
    stall_seconds: float
    stall_episodes: int
    energy_wh: float
    voltage_chatter_hz: float


@dataclass
class AnalysisReport:
    source_file: str
    duration_s: float
    sample_count: int
    min_battery_voltage_v: float
    p5_battery_voltage_v: float
    median_battery_voltage_v: float
    max_battery_voltage_v: float
    min_rail_3v3_v: Optional[float]
    max_rail_3v3_faults: Optional[int]
    max_cpu_temp_c: Optional[float]
    peak_total_current_a: float
    total_energy_wh: float
    battery_health: BatteryHealthReport
    brownout_events: List[BrownoutEventReport]
    subsystem_totals: List[Dict[str, Any]]
    motor_reports: List[MotorAnalysisReport]
    stall_findings: List[Dict[str, Any]]
    pid_inefficiencies: List[Dict[str, Any]]
    can_health: List[Dict[str, Any]]
    recommendations: List[str]


def _compute_battery_regression(
    voltages: List[float],
    currents: List[float],
    brownout_v: float,
) -> BatteryHealthReport:
    pairs = [
        (i, v)
        for v, i in zip(voltages, currents)
        if math.isfinite(v) and math.isfinite(i) and v > brownout_v + 0.25 and i >= 0.0
    ]
    if len(pairs) < 20:
        v_med = _percentile([v for v in voltages if v > 0.5], 0.5) if voltages else 12.6
        return BatteryHealthReport(
            open_circuit_voltage_v=round(v_med, 3),
            internal_resistance_mohms=18.0,
            r_squared=0.0,
            sample_count=len(pairs),
            predicted_voltage_at_100a_v=round(max(0.0, v_med - 1.8), 2),
            max_safe_current_before_brownout_a=round(max(0.0, (v_med - brownout_v) / 0.018), 1),
            grade="INSUFFICIENT_DATA",
            diagnosis="Not enough dynamic current variation to compute R_int reliably.",
        )

    def ols(pts: List[Tuple[float, float]]) -> Tuple[float, float, float]:
        n = len(pts)
        mean_i = sum(p[0] for p in pts) / n
        mean_v = sum(p[1] for p in pts) / n
        s_ii = sum((p[0] - mean_i) ** 2 for p in pts)
        s_vv = sum((p[1] - mean_v) ** 2 for p in pts)
        s_iv = sum((p[0] - mean_i) * (p[1] - mean_v) for p in pts)
        if s_ii < 1e-6:
            return mean_v, 0.018, 0.0
        slope = s_iv / s_ii
        r_ohms = max(0.005, min(0.150, -slope))
        v_oc = mean_v + r_ohms * mean_i
        r2 = (s_iv * s_iv) / (s_ii * s_vv) if s_vv > 1e-9 else 0.0
        return v_oc, r_ohms, r2

    v_oc, r_ohms, r2 = ols(pairs)
    # 1-pass robust residual trimming (remove transient inductive spikes > 0.6V residual)
    residuals = [abs(v - (v_oc - r_ohms * i)) for i, v in pairs]
    med_res = _percentile(residuals, 0.5)
    thresh = max(0.35, 3.0 * med_res)
    inliers = [p for p, res in zip(pairs, residuals) if res <= thresh]
    if len(inliers) >= 20:
        v_oc, r_ohms, r2 = ols(inliers)

    r_mohms = r_ohms * 1000.0
    pred_100a = max(0.0, v_oc - 100.0 * r_ohms)
    max_safe_i = max(0.0, (v_oc - brownout_v) / max(0.005, r_ohms))

    if r_mohms > 38.0 or v_oc < 11.7:
        grade = "F (REPLACE / CHECK WIRING)"
        diag = (
            f"High effective resistance ({r_mohms:.1f} mOhm) or low resting V_oc ({v_oc:.2f}V). "
            "Check battery Beak internal resistance, Anderson SB50 crimp/contacts, and 120A main breaker."
        )
    elif r_mohms > 28.0 or v_oc < 12.1:
        grade = "C (DEGRADED)"
        diag = f"Elevated R_int ({r_mohms:.1f} mOhm); retire from elimination matches or inspect primary wiring."
    elif r_mohms > 21.0:
        grade = "B (FAIR)"
        diag = f"Serviceable battery ({r_mohms:.1f} mOhm, V_oc={v_oc:.2f}V)."
    else:
        grade = "A (HEALTHY)"
        diag = f"Strong battery & primary power path ({r_mohms:.1f} mOhm, V_oc={v_oc:.2f}V)."

    return BatteryHealthReport(
        open_circuit_voltage_v=round(v_oc, 3),
        internal_resistance_mohms=round(r_mohms, 2),
        r_squared=round(r2, 3),
        sample_count=len(inliers) if len(inliers) >= 20 else len(pairs),
        predicted_voltage_at_100a_v=round(pred_100a, 2),
        max_safe_current_before_brownout_a=round(max_safe_i, 1),
        grade=grade,
        diagnosis=diag,
    )


def analyze_series(
    raw_series: Dict[str, List[Tuple[float, Any]]],
    source_name: str,
    brownout_v: float = 6.8,
    sag_warn_v: float = 8.8,
) -> AnalysisReport:
    series = _normalize_series(raw_series)

    # Determine canonical time grid from BatteryVoltage_V (or Power/System/BatteryVoltage_V)
    vbatt_key = next(
        (
            k
            for k in (
                "Power/System/BatteryVoltage_V",
                "Power/System/InputVoltage_V",
                "Robot/BatteryVoltage",
            )
            if k in series and series[k]
        ),
        None,
    )
    if vbatt_key is None:
        # Collect all timestamps across all series
        all_t = sorted({t for pts in series.values() for t, _ in pts})
        if not all_t:
            raise ValueError("No telemetry samples found in log.")
        t_start, t_end = all_t[0], all_t[-1]
        grid = [t_start + i * 0.02 for i in range(max(1, int((t_end - t_start) / 0.02) + 1))]
    else:
        grid = [p[0] for p in series[vbatt_key]]

    n = len(grid)
    duration_s = max(0.0, grid[-1] - grid[0]) if n > 1 else 0.0
    dts = [max(1e-4, min(0.25, grid[i] - grid[i - 1])) for i in range(1, n)]
    dts.append(dts[-1] if dts else 0.02)

    vbatt = [float(v) for v in _sample_zoh(series.get(vbatt_key or "", []), grid, 12.6)]
    is_browned = [
        bool(v)
        for v in _sample_zoh(series.get("Power/System/IsBrownedOut", []), grid, False)
    ]

    # Discover all monitored motors under Power/Motors/<Subsystem>/<Motor>/...
    motor_keys_found: Dict[str, Tuple[str, str]] = {}
    for k in series:
        if k.startswith("Power/Motors/"):
            parts = k.split("/")
            if len(parts) >= 5:
                sub, mot = parts[2], parts[3]
                motor_keys_found[f"{sub}/{mot}"] = (sub, mot)

    motor_data: Dict[str, Dict[str, List[Any]]] = {}
    for mkey in sorted(motor_keys_found):
        prefix = f"Power/Motors/{mkey}/"
        motor_data[mkey] = {
            "supply": [float(x) for x in _sample_zoh(series.get(prefix + "SupplyCurrent_A", []), grid, 0.0)],
            "stator": [float(x) for x in _sample_zoh(series.get(prefix + "StatorCurrent_A", []), grid, 0.0)],
            "volts": [float(x) for x in _sample_zoh(series.get(prefix + "AppliedVoltage_V", []), grid, 0.0)],
            "sup_v": [float(x) for x in _sample_zoh(series.get(prefix + "SupplyVoltage_V", []), grid, 12.0)],
            "vel": [float(x) for x in _sample_zoh(series.get(prefix + "Velocity_RPS", []), grid, 0.0)],
            "temp": [float(x) for x in _sample_zoh(series.get(prefix + "Temp_C", []), grid, 25.0)],
            "stalled": [bool(x) for x in _sample_zoh(series.get(prefix + "IsStalled", []), grid, False)],
        }

    # Total current (use logged EstimatedTotalCurrent_A or reconstruct from motors + 3A quiescent)
    if "Power/System/EstimatedTotalCurrent_A" in series:
        total_current = [
            float(x) for x in _sample_zoh(series["Power/System/EstimatedTotalCurrent_A"], grid, 3.0)
        ]
    else:
        total_current = []
        for idx in range(n):
            s = sum(abs(motor_data[m]["supply"][idx]) for m in motor_data) + 3.0
            total_current.append(s)

    total_energy_wh = sum(
        max(0.0, vbatt[i]) * max(0.0, total_current[i]) * (dts[i] / 3600.0) for i in range(n)
    )

    battery_health = _compute_battery_regression(vbatt, total_current, brownout_v)

    # Subsystem aggregation
    sub_to_motors: Dict[str, List[str]] = defaultdict(list)
    for mkey, (sub, _) in motor_keys_found.items():
        sub_to_motors[sub].append(mkey)

    sub_supply_series: Dict[str, List[float]] = {}
    subsystem_totals: List[Dict[str, Any]] = []
    for sub, mkeys in sorted(sub_to_motors.items()):
        s_arr = [sum(abs(motor_data[m]["supply"][i]) for m in mkeys) for i in range(n)]
        sub_supply_series[sub] = s_arr
        e_wh = sum(
            sum(
                abs(motor_data[m]["supply"][i]) * max(0.0, motor_data[m]["sup_v"][i]) * (dts[i] / 3600.0)
                for m in mkeys
            )
            for i in range(n)
        )
        subsystem_totals.append(
            {
                "subsystem": sub,
                "peak_supply_a": round(max(s_arr) if s_arr else 0.0, 2),
                "avg_supply_a": round(sum(s_arr) / max(1, n), 2),
                "energy_wh": round(e_wh, 4),
                "energy_share_pct": round(100.0 * e_wh / max(1e-6, total_energy_wh), 1),
            }
        )
    subsystem_totals.sort(key=lambda x: x["energy_wh"], reverse=True)

    # Per-motor report + stall + chatter diagnostics
    motor_reports: List[MotorAnalysisReport] = []
    stall_findings: List[Dict[str, Any]] = []
    pid_inefficiencies: List[Dict[str, Any]] = []

    for mkey in sorted(motor_data):
        sub, mot = motor_keys_found[mkey]
        md = motor_data[mkey]
        sup = md["supply"]
        stat = md["stator"]
        volts = md["volts"]
        vel = md["vel"]
        sup_v = md["sup_v"]

        peak_sup = max((abs(x) for x in sup), default=0.0)
        avg_sup = sum(abs(x) for x in sup) / max(1, n)
        peak_stat = max((abs(x) for x in stat), default=0.0)
        rms_stat = math.sqrt(sum(x * x for x in stat) / max(1, n))
        i2t = sum((x * x) * dts[i] for i, x in enumerate(stat))
        max_temp = max(md["temp"], default=25.0)
        energy_wh = sum(abs(sup[i]) * max(0.0, sup_v[i]) * (dts[i] / 3600.0) for i in range(n))

        # Stall detection (also independent of logged boolean so raw motor logs still work)
        stall_sec = 0.0
        stall_eps = 0
        cur_run = 0.0
        in_stall = False
        for i in range(n):
            cond = md["stalled"][i] or (
                abs(stat[i]) >= 22.0 and abs(vel[i]) <= 0.5 and abs(volts[i]) >= 1.5
            )
            if cond:
                cur_run += dts[i]
                if cur_run >= 0.30:
                    if not in_stall:
                        stall_eps += 1
                        in_stall = True
                    stall_sec += dts[i]
            else:
                cur_run = 0.0
                in_stall = False

        if stall_eps > 0:
            stall_findings.append(
                {
                    "motor": mkey,
                    "stall_episodes": stall_eps,
                    "stall_seconds": round(stall_sec, 2),
                    "peak_stator_a": round(peak_stat, 1),
                    "max_temp_c": round(max_temp, 1),
                }
            )

        # Voltage chatter / PID hunting metric: count rapid reversals > 1.5V across ticks
        flips = 0
        prev_dv = 0.0
        for i in range(1, n):
            dv = volts[i] - volts[i - 1]
            if abs(dv) >= 1.2 and dv * prev_dv < 0.0:
                flips += 1
            if abs(dv) >= 0.4:
                prev_dv = dv
        chatter_hz = flips / max(1e-3, duration_s)

        if chatter_hz >= 4.0 and rms_stat >= 8.0:
            pid_inefficiencies.append(
                {
                    "motor": mkey,
                    "issue": "HIGH_FREQUENCY_CONTROL_CHATTER",
                    "chatter_hz": round(chatter_hz, 2),
                    "rms_stator_a": round(rms_stat, 1),
                    "detail": "Rapid voltage reversals under load (check kP/kD/kS or mechanical backlash).",
                }
            )

        motor_reports.append(
            MotorAnalysisReport(
                motor_key=mkey,
                subsystem=sub,
                motor=mot,
                peak_supply_a=round(peak_sup, 2),
                avg_supply_a=round(avg_sup, 2),
                peak_stator_a=round(peak_stat, 2),
                rms_stator_a=round(rms_stat, 2),
                i2t_a2s=round(i2t, 1),
                max_temp_c=round(max_temp, 1),
                stall_seconds=round(stall_sec, 2),
                stall_episodes=stall_eps,
                energy_wh=round(energy_wh, 4),
                voltage_chatter_hz=round(chatter_hz, 2),
            )
        )

    # Check Drum velocity tracking inefficiency if Drum telemetry exists
    if "Drum/Target_RPS" in series and "Drum/Velocity_RPS" in series:
        tgt = [float(x) for x in _sample_zoh(series["Drum/Target_RPS"], grid, 0.0)]
        vel = [float(x) for x in _sample_zoh(series["Drum/Velocity_RPS"], grid, 0.0)]
        active_errs = [abs(t - v) for t, v in zip(tgt, vel) if t > 10.0]
        if len(active_errs) > 25:
            mean_err = sum(active_errs) / len(active_errs)
            if mean_err > 2.2:
                pid_inefficiencies.append(
                    {
                        "motor": "Drum/Master",
                        "issue": "STEADY_STATE_VELOCITY_ERROR",
                        "mean_error_rps": round(mean_err, 2),
                        "detail": "Flywheel velocity tracking error >2.2 RPS (verify kS/kV feedforward and supply limit).",
                    }
                )

    # Brownout & severe sag event segmentation + attribution
    brownout_events: List[BrownoutEventReport] = []
    i = 0
    while i < n:
        is_bo = is_browned[i] or vbatt[i] <= brownout_v
        is_sag = vbatt[i] <= sag_warn_v
        if is_bo or is_sag:
            ev_type = "BROWNOUT" if is_bo else "SEVERE_SAG"
            start_idx = i
            j = i
            gap = 0.0
            while j < n:
                cond = is_browned[j] or vbatt[j] <= (brownout_v if ev_type == "BROWNOUT" else sag_warn_v)
                if is_browned[j] or vbatt[j] <= brownout_v:
                    ev_type = "BROWNOUT"
                if cond:
                    gap = 0.0
                    end_idx = j
                else:
                    gap += dts[j]
                    if gap > 0.4:
                        break
                j += 1

            t_min_win = grid[start_idx] - 1.5
            t_max_win = grid[end_idx] + 0.5
            win_indices = [k for k in range(n) if t_min_win <= grid[k] <= t_max_win]
            min_v = min(vbatt[k] for k in range(start_idx, end_idx + 1))
            peak_i = max(total_current[k] for k in win_indices)

            sub_rank = []
            for sub, s_arr in sub_supply_series.items():
                pk = max(s_arr[k] for k in win_indices)
                avg = sum(s_arr[k] for k in win_indices) / max(1, len(win_indices))
                sub_rank.append({"subsystem": sub, "peak_a": round(pk, 1), "avg_a": round(avg, 1)})
            sub_rank.sort(key=lambda x: x["peak_a"], reverse=True)

            mot_rank = []
            stalled_win = []
            for mkey, md in motor_data.items():
                pk_sup = max(abs(md["supply"][k]) for k in win_indices)
                pk_stat = max(abs(md["stator"][k]) for k in win_indices)
                mot_rank.append(
                    {
                        "motor": mkey,
                        "peak_supply_a": round(pk_sup, 1),
                        "peak_stator_a": round(pk_stat, 1),
                    }
                )
                if any(
                    md["stalled"][k] or (abs(md["stator"][k]) >= 22.0 and abs(md["vel"][k]) <= 0.5)
                    for k in win_indices
                ):
                    stalled_win.append(mkey)
            mot_rank.sort(key=lambda x: x["peak_supply_a"], reverse=True)

            brownout_events.append(
                BrownoutEventReport(
                    event_type=ev_type,
                    start_time_s=round(grid[start_idx], 2),
                    end_time_s=round(grid[end_idx], 2),
                    duration_s=round(max(dts[start_idx], grid[end_idx] - grid[start_idx]), 2),
                    min_voltage_v=round(min_v, 2),
                    peak_total_current_a=round(peak_i, 1),
                    top_subsystems=sub_rank[:4],
                    top_motors=mot_rank[:5],
                    stalled_motors_during_window=stalled_win,
                )
            )
            i = j
        else:
            i += 1

    # CAN bus health
    can_health: List[Dict[str, Any]] = []
    can_buses = sorted({k.split("/")[2] for k in series if k.startswith("Power/CAN/") and len(k.split("/")) >= 4})
    for bus in can_buses:
        util_pts = [float(p[1]) for p in series.get(f"Power/CAN/{bus}/UtilizationPct", [])]
        bo_pts = [int(p[1]) for p in series.get(f"Power/CAN/{bus}/BusOffCount", [])]
        tx_pts = [int(p[1]) for p in series.get(f"Power/CAN/{bus}/TxFullCount", [])]
        rec_pts = [int(p[1]) for p in series.get(f"Power/CAN/{bus}/ReceiveErrorCount", [])]
        tec_pts = [int(p[1]) for p in series.get(f"Power/CAN/{bus}/TransmitErrorCount", [])]
        can_health.append(
            {
                "bus": bus,
                "peak_utilization_pct": round(max(util_pts, default=0.0), 1),
                "p95_utilization_pct": round(_percentile(util_pts, 0.95), 1),
                "max_bus_off": max(bo_pts, default=0),
                "max_tx_full": max(tx_pts, default=0),
                "max_rec": max(rec_pts, default=0),
                "max_tec": max(tec_pts, default=0),
            }
        )

    # Rail & thermal stats
    rail_vals = [float(p[1]) for p in series.get("Power/System/Rail3V3Voltage_V", [])]
    fault_vals = [int(p[1]) for p in series.get("Power/System/Rail3V3Faults", [])]
    cpu_vals = [float(p[1]) for p in series.get("Power/System/CPUTemp_C", [])]

    # Actionable AI recommendations
    recs: List[str] = []
    if any(e.event_type == "BROWNOUT" for e in brownout_events):
        first_bo = next(e for e in brownout_events if e.event_type == "BROWNOUT")
        top_sub = first_bo.top_subsystems[0]["subsystem"] if first_bo.top_subsystems else "Unknown"
        recs.append(
            f"BROWNOUT at t={first_bo.start_time_s:.2f}s (min {first_bo.min_voltage_v:.2f}V, "
            f"peak {first_bo.peak_total_current_a:.0f}A): primary draw was {top_sub}. "
            "Enable/tighten PowerManager progressive load shedding or lower supply current limits."
        )
    if battery_health.internal_resistance_mohms > 28.0:
        recs.append(battery_health.diagnosis)
    if stall_findings:
        worst_stall = max(stall_findings, key=lambda s: s["stall_seconds"])
        recs.append(
            f"Mechanical stall/hard-stop detected on {worst_stall['motor']} "
            f"({worst_stall['stall_seconds']}s, peak {worst_stall['peak_stator_a']}A): "
            "verify soft limits, hard-stop target rotations, or physical jamming."
        )
    if pid_inefficiencies:
        for item in pid_inefficiencies[:3]:
            recs.append(f"Control inefficiency on {item['motor']}: {item['detail']}")
    for c in can_health:
        if c["peak_utilization_pct"] > 75.0 or c["max_bus_off"] > 0 or c["max_tx_full"] > 0:
            recs.append(
                f"CAN bus {c['bus']} warning (peak {c['peak_utilization_pct']}%, "
                f"busOff={c['max_bus_off']}, txFull={c['max_tx_full']}): optimize unused status frames."
            )
    if not recs:
        recs.append("All power, battery, CAN, and motor thermal/stall checks are nominal.")

    return AnalysisReport(
        source_file=source_name,
        duration_s=round(duration_s, 2),
        sample_count=n,
        min_battery_voltage_v=round(min(vbatt), 2),
        p5_battery_voltage_v=round(_percentile(vbatt, 0.05), 2),
        median_battery_voltage_v=round(_percentile(vbatt, 0.5), 2),
        max_battery_voltage_v=round(max(vbatt), 2),
        min_rail_3v3_v=round(min(rail_vals), 3) if rail_vals else None,
        max_rail_3v3_faults=max(fault_vals) if fault_vals else None,
        max_cpu_temp_c=round(max(cpu_vals), 1) if cpu_vals else None,
        peak_total_current_a=round(max(total_current), 1),
        total_energy_wh=round(total_energy_wh, 3),
        battery_health=battery_health,
        brownout_events=brownout_events,
        subsystem_totals=subsystem_totals,
        motor_reports=motor_reports,
        stall_findings=stall_findings,
        pid_inefficiencies=pid_inefficiencies,
        can_health=can_health,
        recommendations=recs,
    )


def format_human_report(rep: AnalysisReport) -> str:
    lines: List[str] = []
    lines.append("=" * 78)
    lines.append(f"ROBOT POWER & DIAGNOSTICS REPORT: {rep.source_file}")
    lines.append("=" * 78)
    lines.append(
        f"Duration: {rep.duration_s:.2f}s | Samples: {rep.sample_count} | "
        f"Energy: {rep.total_energy_wh:.3f} Wh | Peak Current: {rep.peak_total_current_a:.1f} A"
    )
    lines.append(
        f"Battery V: min={rep.min_battery_voltage_v:.2f}V, p5={rep.p5_battery_voltage_v:.2f}V, "
        f"median={rep.median_battery_voltage_v:.2f}V, max={rep.max_battery_voltage_v:.2f}V"
    )
    if rep.min_rail_3v3_v is not None or rep.max_cpu_temp_c is not None:
        lines.append(
            f"SystemCore: 3.3V min={rep.min_rail_3v3_v}V (faults={rep.max_rail_3v3_faults}), "
            f"CPU max={rep.max_cpu_temp_c}C"
        )
    lines.append("")
    bh = rep.battery_health
    lines.append(f"[Battery Health] Grade: {bh.grade}")
    lines.append(
        f"  V_oc={bh.open_circuit_voltage_v:.2f}V | R_int={bh.internal_resistance_mohms:.1f} mOhm "
        f"(R^2={bh.r_squared:.3f}, N={bh.sample_count}) | V@100A={bh.predicted_voltage_at_100a_v:.2f}V | "
        f"MaxSafeI={bh.max_safe_current_before_brownout_a:.0f}A"
    )
    lines.append(f"  {bh.diagnosis}")

    lines.append("")
    lines.append(f"[Brownout & Severe Sag Events] ({len(rep.brownout_events)} detected)")
    if not rep.brownout_events:
        lines.append("  None detected.")
    for idx, ev in enumerate(rep.brownout_events, start=1):
        sub_str = ", ".join(f"{s['subsystem']}:{s['peak_a']}A" for s in ev.top_subsystems)
        mot_str = ", ".join(f"{m['motor']}:{m['peak_supply_a']}A" for m in ev.top_motors[:3])
        lines.append(
            f"  #{idx} {ev.event_type} [{ev.start_time_s:.2f}s..{ev.end_time_s:.2f}s] "
            f"minV={ev.min_voltage_v:.2f}V peakI={ev.peak_total_current_a:.1f}A"
        )
        lines.append(f"      Top Subsystems: {sub_str}")
        lines.append(f"      Top Motors:     {mot_str}")
        if ev.stalled_motors_during_window:
            lines.append(f"      Stalled Motors: {', '.join(ev.stalled_motors_during_window)}")

    lines.append("")
    lines.append("[Subsystem Energy & Current Attribution]")
    for s in rep.subsystem_totals:
        lines.append(
            f"  - {s['subsystem']:<16} peak={s['peak_supply_a']:6.1f}A  avg={s['avg_supply_a']:5.1f}A  "
            f"energy={s['energy_wh']:7.4f}Wh ({s['energy_share_pct']:4.1f}%)"
        )

    lines.append("")
    lines.append(f"[Stalls / Hard-Stop Fighting] ({len(rep.stall_findings)} motors)")
    if not rep.stall_findings:
        lines.append("  None detected.")
    for st in rep.stall_findings:
        lines.append(
            f"  - {st['motor']}: {st['stall_episodes']} episodes ({st['stall_seconds']}s), "
            f"peakStator={st['peak_stator_a']}A, maxTemp={st['max_temp_c']}C"
        )

    lines.append("")
    lines.append(f"[PID / Feedforward Inefficiencies] ({len(rep.pid_inefficiencies)} findings)")
    if not rep.pid_inefficiencies:
        lines.append("  None detected.")
    for pi in rep.pid_inefficiencies:
        lines.append(f"  - {pi['motor']} ({pi['issue']}): {pi['detail']}")

    if rep.can_health:
        lines.append("")
        lines.append("[CAN Bus Health]")
        for c in rep.can_health:
            lines.append(
                f"  - {c['bus']:<8} peak={c['peak_utilization_pct']:5.1f}%  p95={c['p95_utilization_pct']:5.1f}%  "
                f"busOff={c['max_bus_off']}  txFull={c['max_tx_full']}  REC={c['max_rec']}  TEC={c['max_tec']}"
            )

    lines.append("")
    lines.append("[Actionable Recommendations]")
    for r in rep.recommendations:
        lines.append(f"  * {r}")
    lines.append("=" * 78)
    return "\n".join(lines)


def _generate_demo_wpilog(out_path: Path) -> None:
    """Generates a realistic synthetic `.wpilog` featuring normal drive, bad-battery sag/brownout,
    and an intake stall so teams can test the analyzer offline immediately.
    """
    n = 500  # 10 seconds at 50 Hz
    r_int = 0.036  # Degraded battery (36 mOhm)
    v_oc = 12.35
    series: Dict[str, Tuple[str, List[Tuple[float, Any]]]] = defaultdict(lambda: ("double", []))

    for k in range(n):
        t = k * 0.02
        drive_i = 60.0 if 2.0 <= t <= 6.0 else 6.0
        drum_i = 95.0 if 3.5 <= t <= 5.5 else 24.0
        intake_i = 28.0 if 6.5 <= t <= 8.5 else 0.5
        intake_vel = 0.1 if 6.5 <= t <= 8.5 else 0.0  # Stalled at hard stop!
        intake_stator = 29.5 if 6.5 <= t <= 8.5 else 0.5
        tot_i = drive_i + drum_i + intake_i + 3.0
        vb = max(6.3, v_oc - tot_i * r_int)
        bo = vb <= 6.8

        series["Power/System/BatteryVoltage_V"][1].append((t, vb))
        series["Power/System/EstimatedTotalCurrent_A"][1].append((t, tot_i))
        series["Power/System/CPUTemp_C"][1].append((t, 52.0 + 0.2 * t))
        series["Power/System/Rail3V3Voltage_V"][1].append((t, 3.29))
        series["Power/System/Rail3V3Faults"] = ("int64", series["Power/System/Rail3V3Faults"][1] + [(t, 0)])
        series["Power/System/IsBrownedOut"] = ("boolean", series["Power/System/IsBrownedOut"][1] + [(t, bo)])

        for mod in ("FL_Drive", "FR_Drive", "BL_Drive", "BR_Drive"):
            series[f"Power/Motors/Drivetrain/{mod}/SupplyCurrent_A"][1].append((t, drive_i * 0.25))
            series[f"Power/Motors/Drivetrain/{mod}/StatorCurrent_A"][1].append((t, drive_i * 0.4))
            series[f"Power/Motors/Drivetrain/{mod}/AppliedVoltage_V"][1].append((t, 8.0 if drive_i > 10 else 0.0))
            series[f"Power/Motors/Drivetrain/{mod}/SupplyVoltage_V"][1].append((t, vb))
            series[f"Power/Motors/Drivetrain/{mod}/Velocity_RPS"][1].append((t, 40.0 if drive_i > 10 else 0.0))
            series[f"Power/Motors/Drivetrain/{mod}/Temp_C"][1].append((t, 44.0))

        series["Power/Motors/Drum/Right1/SupplyCurrent_A"][1].append((t, drum_i))
        series["Power/Motors/Drum/Right1/StatorCurrent_A"][1].append((t, drum_i * 1.1))
        series["Power/Motors/Drum/Right1/AppliedVoltage_V"][1].append((t, 10.5 if drum_i > 50 else 7.5))
        series["Power/Motors/Drum/Right1/SupplyVoltage_V"][1].append((t, vb))
        series["Power/Motors/Drum/Right1/Velocity_RPS"][1].append((t, 64.0))
        series["Power/Motors/Drum/Right1/Temp_C"][1].append((t, 49.0))

        series["Power/Motors/IntakeDeploy/Deploy1/SupplyCurrent_A"][1].append((t, intake_i))
        series["Power/Motors/IntakeDeploy/Deploy1/StatorCurrent_A"][1].append((t, intake_stator))
        series["Power/Motors/IntakeDeploy/Deploy1/AppliedVoltage_V"][1].append((t, 6.0 if intake_i > 5 else 0.0))
        series["Power/Motors/IntakeDeploy/Deploy1/SupplyVoltage_V"][1].append((t, vb))
        series["Power/Motors/IntakeDeploy/Deploy1/Velocity_RPS"][1].append((t, intake_vel))
        series["Power/Motors/IntakeDeploy/Deploy1/Temp_C"][1].append((t, 54.0))

        series["Power/CAN/CAN_S0/UtilizationPct"][1].append((t, 38.5))
        series["Power/CAN/CAN_S1/UtilizationPct"][1].append((t, 24.0))
        series["Power/CAN/CAN_S4/UtilizationPct"][1].append((t, 16.0))

    write_wpilog(out_path, dict(series))


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(
        description="Analyze WPILib 2027 .wpilog or JSON power logs for brownouts, bad batteries, stalls, and PID issues."
    )
    parser.add_argument("log_file", nargs="?", help="Path to .wpilog or .json/.jsonl file")
    parser.add_argument("--json-out", help="Optional path to write structured JSON diagnostics summary")
    parser.add_argument("--brownout-v", type=float, default=6.8, help="Brownout threshold voltage (default: 6.8V)")
    parser.add_argument("--sag-warn-v", type=float, default=8.8, help="Severe sag threshold voltage (default: 8.8V)")
    parser.add_argument(
        "--generate-demo-wpilog",
        help="Generate a synthetic demo .wpilog at the given path and analyze it",
    )
    args = parser.parse_args(argv)

    if args.generate_demo_wpilog:
        demo_path = Path(args.generate_demo_wpilog)
        _generate_demo_wpilog(demo_path)
        target = demo_path
    elif args.log_file:
        target = Path(args.log_file)
    else:
        parser.error("Provide a log_file path or --generate-demo-wpilog.")
        return 2

    if not target.exists():
        print(f"Error: file not found: {target}", file=sys.stderr)
        return 1

    if target.suffix.lower() == ".wpilog":
        raw_series = read_wpilog(target)
    else:
        raw_series = read_json_log(target)

    report = analyze_series(
        raw_series,
        source_name=str(target),
        brownout_v=args.brownout_v,
        sag_warn_v=args.sag_warn_v,
    )
    print(format_human_report(report))

    if args.json_out:
        out = Path(args.json_out)
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(json.dumps(dataclasses.asdict(report), indent=2), encoding="utf-8")
        print(f"\nWrote JSON diagnostics summary to {out}")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
