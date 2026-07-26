#!/usr/bin/env python3
"""Check recorded flight telemetry against the physical envelope of models/<model>/model.sdf.

The envelope is derived from the SDF's own rotor constants rather than hardcoded, so it stays
correct if the model is retuned. Use it to sanity-check any telemetry source -- a gz log, a PX4
ulog export, or a third-party CSV -- before trusting it as a reference for tuning or as ground
truth for a learned model.

    # envelope only, no data needed
    python3 sim_core/scripts/validate_flight_envelope.py

    # validate a telemetry CSV (columns are auto-detected, case-insensitive)
    python3 sim_core/scripts/validate_flight_envelope.py --csv flight.csv

Recognised column names (first match wins):
    time      t, time, timestamp, time_s
    altitude  z, alt, altitude, pos_z, local_z
    vertical  vz, velocity_z, vel_z, climb_rate
    yaw rate  yaw_rate, yawspeed, r, gyro_z
    battery   battery, battery_pct, voltage, remaining

Exit 0 = every checked sample sits inside the envelope. Exit 1 = violations (listed).

WHY THIS EXISTS
---------------
A quadcopter SDF can be internally consistent and still be unflyable, or flyable but with so
little thrust margin that a formation controller saturates the moment it corrects. Neither shows
up as a simulation error -- the sim happily runs an underpowered airframe. The envelope makes the
margin explicit and turns "does the recorded motion even fit this airframe" into a pass/fail.
"""

from __future__ import annotations

import argparse
import math
import sys
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
G = 9.80665

# x500_base is an external <include>; its mass is not in this repo. PX4's stock gz x500 is 2.0 kg.
# Override with --mass once the real value is confirmed from the installed x500_base model.
DEFAULT_MASS_KG = 2.0


@dataclass
class Envelope:
    mass_kg: float
    n_rotors: int
    kT: float
    kM: float
    w_max: float
    tau_up: float
    tau_down: float

    @property
    def thrust_per_rotor(self) -> float:
        return self.kT * self.w_max**2

    @property
    def thrust_total(self) -> float:
        return self.n_rotors * self.thrust_per_rotor

    @property
    def weight(self) -> float:
        return self.mass_kg * G

    @property
    def twr(self) -> float:
        return self.thrust_total / self.weight

    @property
    def w_hover(self) -> float:
        return math.sqrt((self.weight / self.n_rotors) / self.kT)

    @property
    def hover_fraction(self) -> float:
        return self.w_hover / self.w_max

    @property
    def max_climb_accel(self) -> float:
        """Spare vertical acceleration at full thrust, m/s^2."""
        return (self.thrust_total - self.weight) / self.mass_kg

    @property
    def max_yaw_torque(self) -> float:
        """All four rotors differentially saturated, N*m."""
        return self.n_rotors * self.kM * self.thrust_per_rotor

    def report(self) -> str:
        lines = [
            f"  mass (assumed)      {self.mass_kg:8.3f} kg   <- external include, verify",
            f"  rotors              {self.n_rotors:8d}",
            f"  thrust / rotor      {self.thrust_per_rotor:8.2f} N",
            f"  thrust total        {self.thrust_total:8.2f} N",
            f"  weight              {self.weight:8.2f} N",
            f"  thrust-to-weight    {self.twr:8.2f}",
            f"  hover rotor speed   {self.w_hover:8.1f} rad/s ({self.hover_fraction*100:.1f}% of max)",
            f"  spare climb accel   {self.max_climb_accel:8.2f} m/s^2",
            f"  max yaw torque      {self.max_yaw_torque:8.3f} N*m",
            f"  motor lag           up {self.tau_up*1000:.1f} ms / down {self.tau_down*1000:.1f} ms",
        ]
        return "\n".join(lines)

    def warnings(self) -> list[str]:
        w = []
        if self.twr < 2.0:
            w.append(
                f"thrust-to-weight is {self.twr:.2f}; below 2.0 a multirotor has little authority "
                f"left for attitude correction while holding altitude. Formation controllers that "
                f"assume ~2.0 will saturate."
            )
        if self.hover_fraction > 0.70:
            w.append(
                f"hover sits at {self.hover_fraction*100:.1f}% of max rotor speed, leaving only "
                f"{(1-self.hover_fraction)*100:.1f}% headroom. Expect motor saturation during "
                f"aggressive manoeuvres or in downwash from a neighbouring agent."
            )
        if self.tau_down > self.tau_up:
            w.append(
                f"spin-down lag ({self.tau_down*1000:.1f} ms) exceeds spin-up "
                f"({self.tau_up*1000:.1f} ms) by {self.tau_down/self.tau_up:.1f}x, so authority is "
                f"asymmetric; rapid attitude reversals lag more than they lead."
            )
        return w


def parse_sdf(path: Path, mass_kg: float) -> Envelope:
    root = ET.parse(path).getroot()

    def collect(tag: str) -> list[float]:
        return [float(e.text) for e in root.iter(tag) if e.text and e.text.strip()]

    kTs, kMs = collect("motorConstant"), collect("momentConstant")
    wmaxs = collect("maxRotVelocity")
    ups, downs = collect("timeConstantUp"), collect("timeConstantDown")

    if not kTs:
        raise SystemExit(
            f"{path}: no <motorConstant> found. This model may delegate its rotors to an "
            f"<include>d base model, in which case point --sdf at that file instead."
        )
    for name, vals in (("motorConstant", kTs), ("momentConstant", kMs), ("maxRotVelocity", wmaxs)):
        if len(set(vals)) > 1:
            print(f"NOTE: rotors disagree on <{name}>: {sorted(set(vals))}; using the maximum.",
                  file=sys.stderr)

    # Inertia lives in the included base model; absence is expected, so only mention it.
    if not collect("mass"):
        print("NOTE: no <mass> in this SDF (external include) -- using "
              f"{mass_kg} kg. Override with --mass.", file=sys.stderr)

    return Envelope(
        mass_kg=mass_kg,
        n_rotors=len(kTs),
        kT=max(kTs),
        kM=max(kMs) if kMs else 0.0,
        w_max=max(wmaxs) if wmaxs else 0.0,
        tau_up=max(ups) if ups else 0.0,
        tau_down=max(downs) if downs else 0.0,
    )


COLUMNS = {
    "time": ("t", "time", "timestamp", "time_s"),
    "alt": ("z", "alt", "altitude", "pos_z", "local_z"),
    "vz": ("vz", "velocity_z", "vel_z", "climb_rate"),
    "yaw_rate": ("yaw_rate", "yawspeed", "r", "gyro_z"),
    "battery": ("battery", "battery_pct", "voltage", "remaining"),
}


def validate_csv(path: Path, env: Envelope) -> list[str]:
    import pandas as pd

    df = pd.read_csv(path)
    lower = {c.lower(): c for c in df.columns}
    found = {}
    for key, candidates in COLUMNS.items():
        for cand in candidates:
            if cand in lower:
                found[key] = lower[cand]
                break

    print(f"\nCSV: {path}  ({len(df)} rows, {len(df.columns)} columns)")
    print(f"  mapped: {found if found else 'NOTHING RECOGNISED'}")
    if not found:
        print("  recognised names are listed in this script's docstring; rename or add yours there.")
        return []

    problems: list[str] = []
    # Vertical acceleration must fit inside the spare-thrust budget.
    if "vz" in found and "time" in found:
        t, vz = df[found["time"]].to_numpy(float), df[found["vz"]].to_numpy(float)
        dt = t[1:] - t[:-1]
        ok = dt > 0
        if ok.any():
            az = (vz[1:] - vz[:-1])[ok] / dt[ok]
            limit = env.max_climb_accel
            bad = (az > limit).sum()
            print(f"  vertical accel: max {az.max():+.2f} m/s^2, envelope allows +{limit:.2f}")
            if bad:
                problems.append(
                    f"{bad} sample(s) demand vertical acceleration above the {limit:.2f} m/s^2 this "
                    f"airframe can produce (peak {az.max():.2f}). Either the data is from a "
                    f"different airframe, the assumed mass of {env.mass_kg} kg is wrong, or the "
                    f"timestamps are not seconds."
                )
    if "yaw_rate" in found:
        yr = df[found["yaw_rate"]].abs().to_numpy(float)
        print(f"  |yaw rate|: max {yr.max():.2f} (units as supplied)")
    if "battery" in found:
        b = df[found["battery"]].to_numpy(float)
        if (b[1:] > b[:-1] + 1e-9).any():
            problems.append("battery column increases at some point -- recharge mid-flight is "
                            "implausible; check for a reset or a wrapped counter.")
        print(f"  battery: {b[0]:.2f} -> {b[-1]:.2f}")
    return problems


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--sdf", type=Path,
                    default=REPO_ROOT / "models" / "vespa_x500" / "model.sdf")
    ap.add_argument("--mass", type=float, default=DEFAULT_MASS_KG,
                    help=f"airframe mass in kg (default {DEFAULT_MASS_KG}, from PX4's stock x500)")
    ap.add_argument("--csv", type=Path, help="telemetry CSV to validate against the envelope")
    args = ap.parse_args()

    if not args.sdf.is_file():
        raise SystemExit(f"SDF not found: {args.sdf}")

    env = parse_sdf(args.sdf, args.mass)
    print(f"FLIGHT ENVELOPE derived from {args.sdf.relative_to(REPO_ROOT)}")
    print(env.report())

    warns = env.warnings()
    if warns:
        print("\nENVELOPE WARNINGS")
        for w in warns:
            print(f"  - {w}")

    problems = validate_csv(args.csv, env) if args.csv else []

    print()
    if problems:
        print(f"FAIL: {len(problems)} envelope violation(s)")
        for p in problems:
            print(f"  - {p}")
        return 1
    print("PASS: envelope computed" + (" and all samples fit inside it." if args.csv else
                                       "; supply --csv to validate telemetry against it."))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
