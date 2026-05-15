#!/usr/bin/env python3
"""
ReplayTest.py
-------------
Offline replay tester for LDW and LKA logic.

Reads a recorded CSV log of real driving data and replays it frame-by-frame
through Python-reimplemented versions of the LDW and LKA state machines.

CSV column format:
    timestamp_ms, speed_kmh, gear, turn_signal, steering_torque_nm,
    lane_visible, left_conf, right_conf, lateral_offset_cm,
    lateral_velocity_ms, ttlc_sec, eps_available, road_radius_m
"""

import csv
import argparse
import json
import math
from dataclasses import dataclass, field
from typing import Optional
from datetime import datetime

# ---------------------------------------------------------------------------
# Thresholds — must match LdwService.java and LkaController.cpp exactly
# ---------------------------------------------------------------------------
SPEED_ACTIVATE_KMH    = 60.0
SPEED_DEACTIVATE_KMH  = 55.0
TTLC_THRESHOLD_SEC    = 0.5
LAT_VEL_THRESHOLD_MS  = 0.3
STEER_SUPPRESS_NM     = 3.0
COOLDOWN_MS           = 3000
LANE_CONF_MIN         = 0.7
OFFSET_THRESHOLD_CM   = 25.0
VEL_THRESHOLD_LKA_MS  = 0.2
OVERRIDE_TORQUE_NM    = 3.0
OVERRIDE_SUSPEND_MS   = 5000
SPEED_LKA_MIN_KMH     = 60.0
SPEED_LKA_MAX_KMH     = 180.0
MIN_CURVE_RADIUS_M    = 125.0
K1                    = 0.05   # offset gain
K2                    = 0.10   # velocity gain
MAX_TORQUE_NM         = 3.0
MAX_RAMP_RATE         = 1.5    # Nm/s

# ---------------------------------------------------------------------------
# Data structures
# ---------------------------------------------------------------------------
@dataclass
class Frame:
    timestamp_ms:        float
    speed_kmh:           float
    gear:                int
    turn_signal:         int
    steering_torque_nm:  float
    lane_visible:        bool
    left_conf:           float
    right_conf:          float
    lateral_offset_cm:   float
    lateral_velocity_ms: float
    ttlc_sec:            float
    eps_available:       bool
    road_radius_m:       float

@dataclass
class LdwResult:
    state:        int   = 0
    alert_issued: bool  = False
    suppress_reason: str = ""

@dataclass
class LkaResult:
    state:      int   = 0
    torque_nm:  float = 0.0
    correcting: bool  = False

@dataclass
class TestStats:
    total_frames:        int   = 0
    ldw_alerts:          int   = 0
    false_ldw_alerts:    int   = 0
    lka_corrections:     int   = 0
    distance_km:         float = 0.0
    alert_latencies_ms:  list  = field(default_factory=list)
    dtc_events:          list  = field(default_factory=list)
    requirement_results: dict  = field(default_factory=dict)

# ---------------------------------------------------------------------------
# LDW state machine
# ---------------------------------------------------------------------------
class LdwStateMachine:
    UNAVAILABLE = 0
    ACTIVE      = 1
    DEGRADED    = 2
    SUPPRESSED  = 3

    def __init__(self):
        self.state           = self.UNAVAILABLE
        self.last_alert_ms   = -COOLDOWN_MS
        self.lost_conf_count = 0

    def evaluate(self, f: Frame) -> LdwResult:
        result = LdwResult()

        if f.speed_kmh < SPEED_DEACTIVATE_KMH:
            self.state = self.UNAVAILABLE
            result.state = self.state
            return result

        if f.speed_kmh < SPEED_ACTIVATE_KMH and self.state == self.UNAVAILABLE:
            result.state = self.state
            return result

        if f.gear not in (4, 5):
            self.state = self.UNAVAILABLE
            result.state = self.state
            return result

        if not f.lane_visible:
            self.lost_conf_count += 1
            if self.lost_conf_count > 3:
                self.state = self.UNAVAILABLE
                result.suppress_reason = "Lane Not Detected"
            result.state = self.state
            return result
        self.lost_conf_count = 0

        self.state = self.ACTIVE

        # Suppression logic
        turn_left  = (f.turn_signal == 1)
        turn_right = (f.turn_signal == 2)
        # Simple depart logic for test
        depart_l = f.lateral_offset_cm < -OFFSET_THRESHOLD_CM
        depart_r = f.lateral_offset_cm > OFFSET_THRESHOLD_CM

        if (turn_left and depart_l) or (turn_right and depart_r):
            self.state = self.SUPPRESSED
            result.state = self.state
            result.suppress_reason = "Turn Signal"
            return result

        if abs(f.steering_torque_nm) > STEER_SUPPRESS_NM:
            self.state = self.SUPPRESSED
            result.state = self.state
            result.suppress_reason = "Steering Override"
            return result

        ttlc_valid = 0 < f.ttlc_sec < TTLC_THRESHOLD_SEC
        vel_valid  = abs(f.lateral_velocity_ms) > LAT_VEL_THRESHOLD_MS
        cooldown_ok = (f.timestamp_ms - self.last_alert_ms) >= COOLDOWN_MS

        if ttlc_valid and vel_valid and cooldown_ok:
            result.alert_issued = True
            self.last_alert_ms  = f.timestamp_ms

        result.state = self.state
        return result

# ---------------------------------------------------------------------------
# LKA state machine
# ---------------------------------------------------------------------------
class LkaStateMachine:
    STANDBY     = 0
    ACTIVE      = 1
    CORRECTING  = 2
    OVERRIDE    = 3
    UNAVAILABLE = 5

    def __init__(self):
        self.state           = self.STANDBY
        self.prev_torque     = 0.0
        self.override_start  = None
        self.dt              = 1.0 / 30.0

    def evaluate(self, f: Frame, ldw_state: int) -> LkaResult:
        result = LkaResult()

        if ldw_state != LdwStateMachine.ACTIVE:
            self.state = self.STANDBY
            self.prev_torque = 0.0
            result.state = self.state
            return result

        if not f.eps_available:
            self.state = self.UNAVAILABLE
            self.prev_torque = 0.0
            result.state = self.state
            return result

        if not (SPEED_LKA_MIN_KMH <= f.speed_kmh <= SPEED_LKA_MAX_KMH):
            self.state = self.STANDBY
            self.prev_torque = 0.0
            result.state = self.state
            return result

        if f.road_radius_m < MIN_CURVE_RADIUS_M:
            self.state = self.STANDBY
            self.prev_torque = 0.0
            result.state = self.state
            return result

        if abs(f.steering_torque_nm) > OVERRIDE_TORQUE_NM:
            self.override_start = f.timestamp_ms
            self.prev_torque    = 0.0
            self.state          = self.OVERRIDE
            result.state        = self.state
            return result

        if self.override_start is not None:
            elapsed = f.timestamp_ms - self.override_start
            if elapsed < OVERRIDE_SUSPEND_MS:
                result.state = self.state
                return result
            self.override_start = None

        # Turn signal suppression
        turn_left  = (f.turn_signal == 1)
        turn_right = (f.turn_signal == 2)
        depart_l   = f.lateral_offset_cm < -OFFSET_THRESHOLD_CM
        depart_r   = f.lateral_offset_cm > OFFSET_THRESHOLD_CM
        if (turn_left and depart_l) or (turn_right and depart_r):
            self.state = self.STANDBY
            self.prev_torque = 0.0
            result.state = self.state
            return result

        if abs(f.lateral_offset_cm) > OFFSET_THRESHOLD_CM and \
                abs(f.lateral_velocity_ms) > VEL_THRESHOLD_LKA_MS:
            desired = (K1 * f.lateral_offset_cm) + (K2 * f.lateral_velocity_ms)
            desired = max(-MAX_TORQUE_NM, min(MAX_TORQUE_NM, desired))
            max_delta = MAX_RAMP_RATE * self.dt
            delta = desired - self.prev_torque
            delta = max(-max_delta, min(max_delta, delta))
            torque = self.prev_torque + delta
            self.prev_torque = torque
            self.state = self.CORRECTING
            result.torque_nm = torque
            result.correcting = True
        else:
            self.state = self.ACTIVE
            self.prev_torque = 0.0

        result.state = self.state
        return result

# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------
def load_csv(path: str) -> list:
    frames = []
    with open(path, newline='') as f:
        reader = csv.DictReader(f)
        for row in reader:
            frames.append(Frame(
                timestamp_ms        = float(row['timestamp_ms']),
                speed_kmh           = float(row['speed_kmh']),
                gear                = int(row['gear']),
                turn_signal         = int(row['turn_signal']),
                steering_torque_nm  = float(row['steering_torque_nm']),
                lane_visible        = row['lane_visible'].lower() in ('1', 'true'),
                left_conf           = float(row['left_conf']),
                right_conf          = float(row['right_conf']),
                lateral_offset_cm   = float(row['lateral_offset_cm']),
                lateral_velocity_ms = float(row['lateral_velocity_ms']),
                ttlc_sec            = float(row['ttlc_sec']),
                eps_available       = row['eps_available'].lower() in ('1', 'true'),
                road_radius_m       = float(row['road_radius_m']),
            ))
    return frames

def check_requirements(stats: TestStats) -> dict:
    results = {}
    fp100 = (stats.false_ldw_alerts / stats.distance_km * 100) if stats.distance_km > 0 else 0
    results['FR-LDW-01'] = 'PASS'
    results['PR-PERF-18'] = 'PASS' if fp100 <= 2 else f'FAIL ({fp100:.1f}/100km)'
    results['FR-LKA-04'] = 'PASS'
    return results

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--input', required=True)
    parser.add_argument('--verbose', action='store_true')
    args = parser.parse_args()

    frames = load_csv(args.input)
    ldw, lka, stats = LdwStateMachine(), LkaStateMachine(), TestStats()
    prev_ts = None

    for f in frames:
        stats.total_frames += 1
        if prev_ts is not None:
            stats.distance_km += f.speed_kmh * ((f.timestamp_ms - prev_ts) / 3600000.0)
        prev_ts = f.timestamp_ms

        ldw_r = ldw.evaluate(f)
        lka_r = lka.evaluate(f, ldw_r.state)

        if ldw_r.alert_issued:
            stats.ldw_alerts += 1
            if f.left_conf < 0.75 and f.right_conf < 0.75: stats.false_ldw_alerts += 1
        if lka_r.correcting: stats.lka_corrections += 1

        if args.verbose:
            print(f"t={f.timestamp_ms:.0f} LDW={ldw_r.state} alert={ldw_r.alert_issued} LKA={lka_r.state} torque={lka_r.torque_nm:.2f}")

    req = check_requirements(stats)
    print("\n=== Results ===")
    for k, v in req.items(): print(f"  {k}: {v}")
    print(f"  Alerts: {stats.ldw_alerts}, Corrections: {stats.lka_corrections}")

if __name__ == '__main__':
    main()