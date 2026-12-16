#!/usr/bin/env python3
"""
Hands-off steering response test, about 1 minute, car parked. Changes one steering control at a time and
records how the wheel responds, to learn what each control does:
  - the LCA torque limits (LCA_STEER_LOOSELY / _INV): how they turn into force, and which one gates which side
  - LCA_RATE_OF_CHANGE: how fast the wheel may turn
  - small target gaps: whether the EPS moves at all for a fraction of a degree
Everything else is recorded in the rlog too, so unmapped stock signals can be checked afterwards.

Requirements: car on, in PARK, stopped, openpilot onroad but NOT engaged, hands OFF the wheel.
It aborts if the wheel moves more than MAX_DEV_DEG from where it started, if someone grabs the wheel, or if
the car leaves park. The live testing file is always removed on exit.

Run on the device:
  cd /data/openpilot && python opendbc_repo/opendbc/car/volvo/steering_response_test.py
"""
import csv
import os
import signal
import sys
import time

import openpilot.cereal.messaging as messaging

LIVE_TESTING_FILE = "/data/openpilot/live_testing.txt"
LOG_FILE = "/data/openpilot/steering_response_test.csv"

MAX_DEV_DEG = 8.0        # abort when the wheel is this far from where it started
GRAB_TORQUE = 15         # abort on driver torque above this (someone grabbed the wheel)
FULL = 614               # torque limit saturation
RATE_MAX = 80            # panda caps LCA_RATE_OF_CHANGE at 80 on enabled frames

# (name, target offset deg, + limit (LOOSELY), - limit (LOOSELY_INV, as a positive number), rate, seconds)
STEPS = [
  # limits from full to zero, same target: how the limits turn into force/speed
  ("limit 614", +3.0, 614, 614, RATE_MAX, 2.5),
  ("limit 300", +3.0, 300, 300, RATE_MAX, 2.5),
  ("limit 150", +3.0, 150, 150, RATE_MAX, 2.5),
  ("limit 60", +3.0, 60, 60, RATE_MAX, 2.5),
  ("limit 0", +3.0, 0, 0, RATE_MAX, 2.5),
  # one limit open, the other closed, both directions: which number gates which side
  ("left,  + only", +3.0, 614, 0, RATE_MAX, 2.5),
  ("left,  - only", +3.0, 0, 614, RATE_MAX, 2.5),
  ("right, + only", -3.0, 614, 0, RATE_MAX, 2.5),
  ("right, - only", -3.0, 0, 614, RATE_MAX, 2.5),
  # rate of change
  ("rate 20", +4.0, 614, 614, 20, 2.5),
  ("rate 40", +4.0, 614, 614, 40, 2.5),
  # small gaps at full limit: does a fraction of a degree move the wheel
  ("gap 0.5", +0.5, 614, 614, RATE_MAX, 2.0),
  ("gap 1.0", -1.0, 614, 614, RATE_MAX, 2.0),
]
RETURN_S = 1.5  # back to the start angle at full limit between steps


class Abort(Exception):
  pass


def write_config(angle: float, pos: int, neg: int, rate: int) -> None:
  tmp = LIVE_TESTING_FILE + ".tmp"
  with open(tmp, "w") as f:
    f.write("lat_active=True\n")
    f.write(f"apply_angle={angle:.2f}\n")
    f.write(f"lca.lca_steer_loosely={int(pos)}\n")
    f.write(f"lca.lca_steer_loosely_inv={-int(neg)}\n")
    f.write(f"lca.lca_rate_of_change={int(rate)}\n")
  os.replace(tmp, LIVE_TESTING_FILE)


def clear_config() -> None:
  try:
    os.remove(LIVE_TESTING_FILE)
  except FileNotFoundError:
    pass


def main() -> int:
  sm = messaging.SubMaster(["carState", "selfdriveState", "deviceState"])
  t_wait = time.monotonic()
  while not (sm.recv_frame["carState"] and sm.recv_frame["deviceState"]):
    sm.update(100)
    if time.monotonic() - t_wait > 5:
      print("no carState/deviceState: is openpilot running and onroad (car on)?")
      return 1

  cs = sm["carState"]
  checks = {
    "openpilot onroad": sm["deviceState"].started,
    "in park": str(cs.gearShifter) == "park",
    "stopped": cs.vEgo < 0.1,
    "openpilot not engaged": not sm["selfdriveState"].enabled,
    "hands off": abs(cs.steeringTorque) < 5,
  }
  for name, ok in checks.items():
    print(f"  [{'ok' if ok else 'NO'}] {name}")
  if not all(checks.values()):
    print("not starting")
    return 1

  # baseline: hands off, openpilot not steering
  base = []
  t_end = time.monotonic() + 2.0
  while time.monotonic() < t_end:
    sm.update(20)
    if sm.updated["carState"]:
      base.append(sm["carState"].steeringAngleDeg)
  a0 = sum(base) / len(base)
  print(f"start angle {a0:+.2f} deg; running {len(STEPS)} steps, ~{sum(s[5] for s in STEPS) + RETURN_S * len(STEPS):.0f} s. Hands off.")

  rows = []
  t0 = time.monotonic()

  def run(name, target, pos, neg, rate, dur):
    write_config(target, pos, neg, rate)
    t_end = time.monotonic() + dur
    samples = []
    while time.monotonic() < t_end:
      sm.update(20)
      if not sm.updated["carState"]:
        continue
      c = sm["carState"]
      if abs(c.steeringAngleDeg - a0) > MAX_DEV_DEG:
        raise Abort(f"wheel moved {c.steeringAngleDeg - a0:+.1f} deg from start")
      if abs(c.steeringTorque) > GRAB_TORQUE:
        raise Abort(f"driver torque {c.steeringTorque:.0f}: someone grabbed the wheel")
      if str(c.gearShifter) != "park" or c.vEgo > 0.5:
        raise Abort("car left park or is moving")
      t = time.monotonic() - t0
      samples.append((t, c.steeringAngleDeg))
      rows.append([round(t, 3), name, round(target, 2), pos, neg, rate, round(c.steeringAngleDeg, 3), c.steeringTorque])
    return samples

  try:
    for name, offset, pos, neg, rate, dur in STEPS:
      samples = run(name, a0 + offset, pos, neg, rate, dur)
      start, end = samples[0][1], samples[-1][1]
      moved = end - start
      # time to cover 63% of the move, if it moved
      t63 = next((t - samples[0][0] for t, a in samples if abs(a - start) >= 0.63 * abs(moved)), float("nan")) if abs(moved) > 0.1 else float("nan")
      print(f"  {name:15s} target {offset:+.1f}  moved {moved:+.2f} deg  t63 {t63:4.2f}s")
      run("return", a0, FULL, FULL, RATE_MAX, RETURN_S)
  except Abort as e:
    print(f"ABORTED: {e}")
    return 2
  finally:
    clear_config()
    with open(LOG_FILE, "w", newline="") as f:
      w = csv.writer(f)
      w.writerow(["t", "step", "target", "limit_pos", "limit_neg", "rate", "angle", "driver_torque"])
      w.writerows(rows)
    print(f"steering released; samples in {LOG_FILE} (and the rlog)")
  return 0


if __name__ == "__main__":
  signal.signal(signal.SIGTERM, lambda *_: (clear_config(), sys.exit(1)))
  try:
    sys.exit(main())
  except KeyboardInterrupt:
    clear_config()
    print("stopped, steering released")
    sys.exit(1)
