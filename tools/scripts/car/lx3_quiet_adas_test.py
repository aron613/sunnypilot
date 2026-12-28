#!/usr/bin/env python3
"""
PARKED-ONLY test for the 2026 Hyundai Palisade (LX3).

Question: can the car's ADAS Driving ECU (the "driving-assist computer", 0x730) be told to stop talking for a few
seconds, what goes missing when it does, and does everything come back?

  lx3_quiet_adas_test.py             look only: listens and reads fault codes, silences nothing
  lx3_quiet_adas_test.py --silence   the real test: 5 seconds of silence, then restore and check
  lx3_quiet_adas_test.py --check     after switching the car off and on: is everything still as before the test?

While the ECU is silent the car has NO automatic emergency braking and no blind-spot warning.

What keeps it safe:
- The panda is put in its diagnostics-only mode (elm327). Its firmware then refuses anything but 8-byte diagnostic
  frames, so no gas, brake, steering or button message can be sent, and the harness relay is closed (stock wiring).
- It refuses to start, and restores at once, unless the car is in Park with all four wheels at zero.
- The restore runs on every way out: success, error, leaving Park, Ctrl+C, a closed ssh window.
- If this program or the device dies outright, nothing keeps the diagnostic session alive any more. By the UDS standard
  (ISO 14229) the ECU then drops the session after about 5 seconds and talks again. That is the standard, not something
  proven on this car; switching the car off is the fallback.
- Fault codes are only read, never cleared.
"""
import argparse
import collections
import datetime
import gzip
import json
import os
import signal
import sys
import time

from opendbc.car.structs import CarParams
from opendbc.car.uds import CONTROL_TYPE, DTC_REPORT_TYPE, MESSAGE_TYPE, SESSION_TYPE, NegativeResponseError, UdsClient

ADAS_ADDR = 0x730
BUS = 1  # E-CAN
READ_CODES_FROM = {0x730: "driving-assist computer", 0x7d4: "power steering", 0x7d1: "brakes (ESC)", 0x7c4: "front camera"}

LISTEN_TIME = 5.    # s, before and after
QUIET_TIME = 5.     # s, how long the ECU stays silent
QUIET_SETTLE = 0.3  # s, messages already on their way
RETURN_TIME = 30.   # s, how long everything may take to come back
SELF_RECOVERY_TIME = 8.  # s without tester present, longer than the 5 s session timeout of the standard
KEEPALIVE = 1.      # s, tester present interval while silent
HEARTBEAT = 0.5     # s, the panda goes silent by itself without it
STALE = 0.5         # s, gear and speed must be this fresh
UDS_TIMEOUT = 0.5   # s
RESTORE_TRIES = 5

DATA_DIR = "/data/media/0/lx3_quiet_adas_test"

# name: (address, start bit, length), little endian. These must read the same after the test as before it.
STATUS = {
  "emergency braking setting": (0x160, 24, 2),
  "emergency braking icon": (0x161, 24, 3),
  "emergency braking icon 2": (0x161, 27, 3),
  "dash alert 1": (0x161, 128, 6),
  "dash alert 2": (0x161, 134, 5),
  "dash alert 3": (0x161, 139, 5),
  "dash alert 4": (0x161, 144, 8),
  "dash alert 5": (0x161, 152, 5),
  "fault: forward safety": (0x162, 213, 3),
  "fault: emergency braking": (0x162, 216, 3),
  "fault: lane safety": (0x162, 219, 3),
  "fault: speed limit assist": (0x162, 222, 3),
  "fault: driver attention": (0x162, 225, 3),
  "fault: high beam assist": (0x162, 228, 3),
  "fault: smart cruise": (0x162, 231, 3),
  "fault: lane following": (0x162, 234, 3),
  "fault: highway assist": (0x162, 237, 3),
  "fault: lane change assist": (0x162, 240, 3),
  "fault: driving assist system": (0x162, 246, 3),
  "blind-spot warning available": (0x1ba, 24, 1),
  "blind-spot warning equipped": (0x1ba, 28, 2),
  "blind-spot avoidance available": (0x1ba, 64, 1),
  "power steering warning lamp": (0xea, 24, 3),
  "power steering lane assist fault": (0xea, 54, 2),
}
# messages that must be there for a pass: emergency braking and dash state, blind spot, cruise, steering relay
MUST_HAVE = (0x160, 0x161, 0x162, 0x1a0, 0x1ba, 0xcb)

DONT_DRIVE = """
  ****************************************************************
  FAIL - DON'T DRIVE THE CAR YET
  1. Switch the car off, get out, lock it and wait 10 minutes.
  2. Start it again and stay in Park.
  3. Run this program again with --check.
  Drive only if that says PASS and the dash shows no warnings.
  If not, have the car looked at before driving it.
  ****************************************************************"""


class Stop(Exception):
  """a reason to stop and restore"""


def ignore_interrupts() -> None:
  for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
    signal.signal(s, signal.SIG_IGN)


def interrupted(signum, frame) -> None:
  # only the first one counts: a second Ctrl+C or a closed window must not interrupt the restore
  ignore_interrupts()
  raise KeyboardInterrupt(f"interrupted ({signal.Signals(signum).name})")


def say(*args) -> None:
  # the ssh window may be gone, that must never keep the restore from running
  try:
    print(*args, flush=True)
  except OSError:
    pass


def get_bits(dat: bytes, start: int, length: int) -> int:
  return (int.from_bytes(dat, "little") >> start) & ((1 << length) - 1)


class Car:
  """Everything goes through here: records all traffic, watches Park and speed, keeps the panda alive"""

  def __init__(self, panda):
    self.panda = panda
    self.guard = False
    self.frames: list[tuple[float, int, int, bytes]] = []
    self.last: dict[int, tuple[float, bytes]] = {}
    self.last_heartbeat = 0.

  def can_send(self, addr, dat, bus, timeout=0) -> None:
    assert bus == BUS and addr in READ_CODES_FROM and len(dat) <= 8
    self.panda.can_send(addr, bytes(dat).ljust(8, b"\x00"), bus, timeout=timeout)

  def can_recv(self):
    now = time.monotonic()
    if now - self.last_heartbeat > HEARTBEAT:
      self.panda.send_heartbeat(engaged=False)
      self.last_heartbeat = now

    msgs = self.panda.can_recv()
    now = time.monotonic()
    for addr, dat, bus in msgs:
      self.frames.append((now, addr, bus, bytes(dat)))
      if bus == BUS:
        self.last[addr] = (now, bytes(dat))
    if self.guard:
      self.check_parked()
    return msgs

  def not_parked_reason(self) -> str | None:
    now = time.monotonic()
    for addr in (0x130, 0x40, 0xa0):
      if addr not in self.last or now - self.last[addr][0] > STALE:
        return "can't read the gear and wheel speeds. Is the car on?"
    if get_bits(self.last[0x130][1], 64, 3) != 1 or get_bits(self.last[0x40][1], 32, 3) != 0:
      return "the car is not in Park"
    if any(get_bits(self.last[0xa0][1], s, 14) != 0 for s in (64, 80, 96, 112)):
      return "a wheel is turning"
    return None

  def check_parked(self) -> None:
    reason = self.not_parked_reason()
    if reason is not None:
      raise Stop(reason)

  def listen(self, seconds: float, each=None) -> tuple[float, float]:
    start = time.monotonic()
    while time.monotonic() - start < seconds:
      self.can_recv()
      if each is not None:
        each()
      time.sleep(0.002)
    return start, time.monotonic()

  def rates(self, window: tuple[float, float]) -> dict[str, float]:
    count = collections.Counter((bus, addr) for t, addr, bus, _ in self.frames if window[0] <= t <= window[1] and bus < 3)
    # diagnostic replies are not the car's normal traffic
    return {f"{bus}:{addr:#x}": n / (window[1] - window[0]) for (bus, addr), n in count.items() if not 0x700 <= addr <= 0x7ff}

  def status(self) -> dict[str, int | None]:
    return {name: get_bits(self.last[a][1], s, n) if a in self.last else None for name, (a, s, n) in STATUS.items()}


def client(car: Car, addr: int) -> UdsClient:
  return UdsClient(car, addr, bus=BUS, timeout=UDS_TIMEOUT, response_pending_timeout=3)


def read_codes(car: Car) -> dict[str, dict[str, int] | None]:
  """fault codes and their status byte per ECU, None if it does not answer. Reading does not change them."""
  codes: dict[str, dict[str, int] | None] = {}
  for addr, name in READ_CODES_FROM.items():
    try:
      dat = client(car, addr).read_dtc_information(DTC_REPORT_TYPE.DTC_BY_STATUS_MASK)
      codes[name] = {dat[i:i + 3].hex(): dat[i + 3] for i in range(1, len(dat) - 3, 4)}
    except Stop:
      raise
    except Exception:
      codes[name] = None
  return codes


def new_codes(before: dict, after: dict) -> list[str]:
  """codes that were not there before, or whose 'failing right now' bit was not set before"""
  ret = []
  for name, codes in after.items():
    old = before.get(name)
    if codes is None or old is None:
      continue
    ret += [f"{name}: {c}{' (failing right now)' if s & 1 else ' (stored)'}" for c, s in codes.items()
            if (c not in old) or ((s & 1) and not (old[c] & 1))]
  return ret


def silence(car: Car) -> None:
  uds = client(car, ADAS_ADDR)
  uds.diagnostic_session_control(SESSION_TYPE.EXTENDED_DIAGNOSTIC)
  # still receives, stops transmitting: the least intrusive form
  uds.communication_control(CONTROL_TYPE.ENABLE_RX_DISABLE_TX, MESSAGE_TYPE.NORMAL)


def restore(car: Car) -> bool:
  """Tell the ECU to talk again and leave the diagnostic session. True if it confirmed either."""
  car.guard = False  # from here on nothing may get in the way, whatever the car is doing
  uds = client(car, ADAS_ADDR)
  confirmed = False
  for step in (lambda: uds.communication_control(CONTROL_TYPE.ENABLE_RX_ENABLE_TX, MESSAGE_TYPE.NORMAL),
               lambda: uds.diagnostic_session_control(SESSION_TYPE.DEFAULT)):
    for _ in range(RESTORE_TRIES):
      try:
        step()
        confirmed = True
        break
      except NegativeResponseError:
        break  # it answers but refuses, repeating won't help: the session has already ended
      except Exception as e:
        say(f"  no answer to the restore message ({type(e).__name__}), trying again")
        time.sleep(0.1)
  return confirmed


def compare(baseline: dict, rates: dict, status: dict) -> list[str]:
  problems = [f"message {k} is missing or slow ({rates.get(k, 0.):.0f} per second, was {r:.0f})"
              for k, r in baseline["rates"].items() if r >= 1. and rates.get(k, 0.) < 0.7 * r - 0.5]
  problems += [f"{name} changed from {baseline['status'].get(name)} to {v}"
               for name, v in status.items() if v != baseline["status"].get(name)]
  return problems


def wait_until_back(car: Car, baseline: dict) -> list[str]:
  end = time.monotonic() + RETURN_TIME
  while True:
    problems = compare(baseline, car.rates(car.listen(LISTEN_TIME)), car.status())
    if not problems or time.monotonic() > end:
      return problems


def take_baseline(car: Car) -> dict:
  say(f"Listening to the car for {LISTEN_TIME:.0f} seconds...")
  rates = car.rates(car.listen(LISTEN_TIME))
  car.check_parked()
  car.guard = True
  missing = [hex(a) for a in MUST_HAVE if rates.get(f"{BUS}:{a:#x}", 0.) < 5.]
  if missing:
    raise Stop(f"expected messages are missing before the test even started: {', '.join(missing)}")
  status = car.status()
  faults = [n for n, v in status.items() if v and (n.startswith("fault") or "warning lamp" in n or "assist fault" in n)]
  if faults:
    raise Stop(f"the car already shows a problem: {', '.join(faults)}")
  codes = read_codes(car)
  for name, c in codes.items():
    say(f"  {name}: {'does not answer' if c is None else f'{len(c)} fault code(s) on record'}")
  return {"rates": rates, "status": status, "codes": codes}


def run_silence(car: Car, report: dict) -> bool:
  """True if the car is back to how it was"""
  baseline = report["before"] = take_baseline(car)
  car.save_baseline(baseline)

  touched = False
  quiet = None
  last_keepalive = 0.

  def keepalive():
    nonlocal last_keepalive
    if time.monotonic() - last_keepalive > KEEPALIVE:
      car.can_send(ADAS_ADDR, b"\x02\x3e\x80", BUS)  # tester present, no reply wanted
      last_keepalive = time.monotonic()

  try:
    try:
      say("Asking the driving-assist computer to go silent...")
      touched = True
      silence(car)
      report["accepted"] = True
      say(f"It agreed. Watching for {QUIET_TIME:.0f} seconds. Look at the dash and remember any warnings.")
      start, end = car.listen(QUIET_TIME, keepalive)
      quiet = (start + QUIET_SETTLE, end)
    except NegativeResponseError as e:
      report["accepted"] = False
      report["refusal"] = str(e)
      say(f"It refused: {e}")
    except (Stop, KeyboardInterrupt) as e:
      report["stopped"] = str(e) or "Ctrl+C"
      say(f"\nSTOPPING: {report['stopped']}")
    except Exception as e:
      report["stopped"] = f"{type(e).__name__}: {e}"
      say(f"\nSTOPPING after an error: {report['stopped']}")
  finally:
    try:
      ignore_interrupts()
    except KeyboardInterrupt as e:
      report["stopped"] = str(e)
    if touched:
      say("Restoring...")
      report["restore_confirmed"] = restore(car)

  if quiet is not None:
    r = car.rates(quiet)
    report["silent"] = sorted(k for k, v in baseline["rates"].items() if v >= 1. and r.get(k, 0.) < 0.1 * v)
    report["during_status"] = car.status()

  say("Checking that everything is back...")
  if not report["restore_confirmed"]:
    say("The restore was not confirmed. Leaving the computer alone so that its session can time out by itself.")
    car.listen(SELF_RECOVERY_TIME)
  problems = wait_until_back(car, baseline)
  report["after"] = {"status": car.status(), "codes": read_codes(car)}
  report["new_codes"] = new_codes(baseline["codes"], report["after"]["codes"])
  problems += [f"new fault: {c}" for c in report["new_codes"] if "failing right now" in c]
  if any(baseline["codes"][n] is not None and c is None for n, c in report["after"]["codes"].items()):
    problems.append("a computer that answered before the test does not answer now")
  report["problems"] = problems
  return not problems


def run_check(car: Car, report: dict) -> bool:
  baseline = car.load_baseline()
  say("Comparing with how the car was before the test...")
  car.listen(1.)
  car.check_parked()
  problems = wait_until_back(car, baseline)
  report["after"] = {"status": car.status(), "codes": read_codes(car)}
  report["new_codes"] = new_codes(baseline["codes"], report["after"]["codes"])
  problems += [f"new fault: {c}" for c in report["new_codes"] if "failing right now" in c]
  report["problems"] = problems
  return not problems


class SavedCar(Car):
  def __init__(self, panda, data_dir: str):
    super().__init__(panda)
    self.data_dir = data_dir
    os.makedirs(data_dir, exist_ok=True)
    self.baseline_path = os.path.join(data_dir, "baseline.json")

  def save_baseline(self, baseline: dict) -> None:
    with open(self.baseline_path, "w") as f:
      json.dump(baseline, f)

  def load_baseline(self) -> dict:
    if not os.path.exists(self.baseline_path):
      raise Stop("there is no earlier test to compare with")
    with open(self.baseline_path) as f:
      return json.load(f)

  def save(self, mode: str, report: dict) -> None:
    try:
      path = os.path.join(self.data_dir, f"{datetime.datetime.now():%Y%m%d_%H%M%S}_{mode}")
      with open(path + ".json", "w") as f:
        json.dump(report, f, indent=2)
      with gzip.open(path + "_can.csv.gz", "wt", compresslevel=1) as f:
        f.writelines(f"{t:.4f},{bus},{addr:#x},{dat.hex()}\n" for t, addr, bus, dat in self.frames)
      say(f"\nSaved to {path}.json and {path}_can.csv.gz")
    except OSError as e:
      say(f"\nCould not save the log: {e}")


def print_result(mode: str, report: dict, ok: bool) -> None:
  if mode == "silence":
    if report.get("accepted") and "silent" in report:
      say(f"\nWent silent: {len(report['silent'])} messages: {', '.join(report['silent']) or 'none'}")
      changed = [f"{n} {report['before']['status'][n]} -> {v}" for n, v in report["during_status"].items() if v != report["before"]["status"][n]]
      say(f"Status changes while silent: {', '.join(changed) or 'none'}")
    elif report.get("accepted") is False:
      say("\nThe computer does not accept being silenced this way.")
  if report.get("new_codes"):
    say("New fault codes (nothing was cleared):", "; ".join(report["new_codes"]))
  for p in report.get("problems", []):
    say(f"PROBLEM: {p}")
  if ok:
    say("\nPASS - everything reads the same as before. Still look at the dash: if it shows a warning, don't drive.")
  else:
    say(DONT_DRIVE)


def run(panda, mode: str, data_dir: str = DATA_DIR) -> int:
  """0: fine, 1: don't drive, 2: did not start"""
  car = SavedCar(panda, data_dir)
  report: dict = {"mode": mode}
  ok = False
  try:
    if mode == "look":
      report["before"] = take_baseline(car)
      say(f"\nLOOK ONLY: the car is in Park, {len(report['before']['rates'])} different messages seen. Nothing was silenced.")
      return 0
    ok = run_silence(car, report) if mode == "silence" else run_check(car, report)
    print_result(mode, report, ok)
    return 0 if ok else 1
  except (Stop, KeyboardInterrupt) as e:
    report["stopped"] = str(e) or "Ctrl+C"
    if "restore_confirmed" in report or mode == "check":
      say(f"\nCould not finish the check: {report['stopped']}")
      say(DONT_DRIVE)
      return 1
    say(f"\nNOT STARTED: {report['stopped']}. Nothing was silenced.")
    return 2
  except Exception as e:
    report["stopped"] = f"{type(e).__name__}: {e}"
    if "restore_confirmed" in report or "accepted" in report or mode == "check":
      say(f"\nLost the car while checking: {report['stopped']}")
      say(DONT_DRIVE)
      return 1
    say(f"\nNOT STARTED because of an error: {report['stopped']}. Nothing was silenced.")
    return 2
  finally:
    car.save(mode, report)


def openpilot_running() -> bool:
  for pid in filter(str.isdigit, os.listdir("/proc")):
    try:
      with open(f"/proc/{pid}/cmdline", "rb") as f:
        if b"pandad" in f.read():
          return True
    except OSError:
      pass
  return False


def main() -> int:
  parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  group = parser.add_mutually_exclusive_group()
  group.add_argument("--silence", action="store_true", help="the real test: silence the ECU for 5 seconds")
  group.add_argument("--check", action="store_true", help="compare the car with how it was before the last test")
  args = parser.parse_args()
  mode = "silence" if args.silence else "check" if args.check else "look"

  if openpilot_running():
    say("NOT STARTED: openpilot is still running. Stop it first: sudo systemctl stop comma")
    return 2

  if mode == "silence":
    say("For about 5 seconds the car will have NO automatic emergency braking and NO blind-spot warning.")
    say("Warnings may appear on the dash and fault codes may be stored. Stay in Park, foot on the brake, parking brake on.")
    if input("Type PARKED to start, anything else to leave: ").strip() != "PARKED":
      say("Nothing was done.")
      return 2

  for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
    signal.signal(s, interrupted)

  from panda import Panda
  panda = Panda(disable_checks=False, cli=False)
  try:
    panda.set_power_save(False)
    # same bus setup as openpilot: send CAN-FD frames on CAN-FD buses
    for bus in range(3):
      panda.set_canfd_auto(bus, True)
    # diagnostics only, bus 1 on the car harness and not on the OBD port (param 1)
    panda.set_safety_mode(CarParams.SafetyModel.elm327, 1)
    health = panda.health()
    if health["safety_mode"] != CarParams.SafetyModel.elm327 or health["safety_param"] != 1:
      say("NOT STARTED: the panda did not go into its diagnostics-only mode.")
      return 2
    return run(panda, mode)
  finally:
    try:
      panda.set_safety_mode(CarParams.SafetyModel.silent)
      panda.close()
    except Exception as e:
      say(f"Could not close the panda cleanly ({type(e).__name__}); it goes silent by itself within 5 seconds.")


if __name__ == "__main__":
  sys.exit(main())
