import importlib.util
import json
import os
import signal
import time

import pytest

spec = importlib.util.spec_from_file_location("lx3_quiet_adas_test", os.path.join(os.path.dirname(__file__), "..", "lx3_quiet_adas_test.py"))
t = importlib.util.module_from_spec(spec)
spec.loader.exec_module(t)

HZ = 50
ADAS_MSGS = (0xcb, 0x160, 0x161, 0x162, 0x1a0, 0x1ba)
CAR_MSGS = (0x40, 0x130, 0xa0, 0xea)


class FakeCar:
  """A panda on a car whose ADAS ECU follows the UDS standard, with ways to misbehave"""

  def __init__(self, **kw):
    self.accepts = kw.get("accepts", True)              # agrees to go silent
    self.deaf_after_silence = kw.get("deaf", False)     # ignores the restore messages
    self.session_timeout = kw.get("session_timeout", 0.6)
    self.stays_silent = kw.get("stays_silent", False)   # never comes back
    self.fault_after = kw.get("fault_after", False)     # comes back with a dash fault
    self.park_until = kw.get("park_until")              # seconds of silence until the driver leaves Park
    self.roll_until = kw.get("roll_until")
    self.signal_after = kw.get("signal_after")          # seconds of silence until Ctrl+C
    self.unplug_after = kw.get("unplug_after")
    self.gear, self.speed = kw.get("gear", 1), kw.get("speed", 0)
    self.codes = {a: {} for a in t.READ_CODES_FROM}
    self.new_code = kw.get("new_code")
    self.sent: list[tuple[int, bytes]] = []
    self.replies: list[tuple[int, bytes, int]] = []
    self.extended, self.silent, self.silent_since, self.was_silent = False, False, 0., False
    self.last_tester = 0.
    self.next_tx = time.monotonic()
    self.max_silence = 0.

  def send_heartbeat(self, engaged=True):
    assert engaged is False

  def _reply(self, addr, dat):
    self.replies.append((addr + 8, bytes([len(dat)]) + dat + b"\xaa" * (7 - len(dat)), 1))

  def can_send(self, addr, dat, bus, timeout=0):
    assert len(dat) == 8 and bus == 1
    self._tick()
    self.sent.append((addr, dat))
    req = dat[1:1 + dat[0]]
    if addr == 0x730:
      if self.was_silent and self.deaf_after_silence and req != b"\x3e\x80":
        return
      self.last_tester = time.monotonic()
      if req == b"\x10\x03":
        self.extended = True
        self._reply(addr, b"\x50\x03\x00\x32")
      elif req == b"\x28\x01\x01":
        if self.accepts:
          self.silent, self.silent_since, self.was_silent = True, time.monotonic(), True
          self._reply(addr, b"\x68\x01")
        else:
          self._reply(addr, b"\x7f\x28\x22")
      elif req == b"\x28\x00\x01":
        self._talk()
        self._reply(addr, b"\x68\x00")
      elif req == b"\x10\x01":
        self._talk()
        self.extended = False
        self._reply(addr, b"\x50\x01\x00\x32")
    if req == b"\x19\x02\xff":
      codes = dict(self.codes[addr])
      if self.new_code and self.was_silent and addr == 0x730:
        codes[bytes.fromhex("c12345")] = self.new_code
      self._reply(addr, b"\x59\x02\xff" + b"".join(c + bytes([s]) for c, s in codes.items()))

  def _talk(self):
    if self.silent and not self.stays_silent:
      self.max_silence = max(self.max_silence, time.monotonic() - self.silent_since)
      self.silent = False

  def _tick(self):
    now = time.monotonic()
    if self.extended and now - self.last_tester > self.session_timeout:
      self.extended = False
      self._talk()

  def can_recv(self):
    self._tick()
    now = time.monotonic()
    quiet = now - self.silent_since if self.silent else 0.
    if self.unplug_after and quiet > self.unplug_after:
      self.unplugged = True
    if getattr(self, "unplugged", False):
      raise OSError("panda gone")
    if self.signal_after and quiet > self.signal_after:
      self.signal_after = None
      os.kill(os.getpid(), signal.SIGINT)
      os.kill(os.getpid(), signal.SIGINT)  # impatient
    msgs, self.replies = self.replies, []
    if now < self.next_tx:
      return msgs
    self.next_tx = now + 1 / HZ
    gear = 4 if self.park_until and quiet > self.park_until else self.gear
    speed = 5 if self.roll_until and quiet > self.roll_until else self.speed
    for a in CAR_MSGS + (() if self.silent else ADAS_MSGS):
      dat = bytearray(32)
      if a == 0x130:
        dat[8] = gear
      elif a == 0x40:
        dat[4] = 0 if gear == 1 else 5
      elif a == 0xa0:
        dat[8] = speed
      elif a == 0x162 and self.fault_after and self.was_silent:
        dat[27] = 1
      msgs.append((a, bytes(dat), 1))
    return msgs


@pytest.fixture(autouse=True)
def fast(monkeypatch):
  for k, v in {"LISTEN_TIME": 0.4, "QUIET_TIME": 0.6, "QUIET_SETTLE": 0.05, "RETURN_TIME": 0.8, "SELF_RECOVERY_TIME": 0.8,
               "KEEPALIVE": 0.1, "UDS_TIMEOUT": 0.1, "RESTORE_TRIES": 2}.items():
    monkeypatch.setattr(t, k, v)
  old = {s: signal.getsignal(s) for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)}
  for s in old:
    signal.signal(s, t.interrupted)
  yield
  for s, h in old.items():
    signal.signal(s, h)


def report(tmp_path, mode="silence"):
  return json.loads(next(p for p in tmp_path.iterdir() if p.name.endswith(f"_{mode}.json")).read_text())


def test_look_only_sends_nothing_but_code_reads(tmp_path):
  car = FakeCar()
  assert t.run(car, "look", str(tmp_path)) == 0
  assert {d for _, d in car.sent} == {b"\x03\x19\x02\xff\x00\x00\x00\x00"}


def test_silence_and_return(tmp_path, capsys):
  car = FakeCar()
  assert t.run(car, "silence", str(tmp_path)) == 0
  r = report(tmp_path)
  assert r["accepted"] and r["restore_confirmed"] and not r["problems"]
  assert r["silent"] == sorted(f"1:{a:#x}" for a in ADAS_MSGS)
  assert not car.silent and not car.extended
  assert "PASS" in capsys.readouterr().out
  # and the later check agrees
  assert t.run(car, "check", str(tmp_path)) == 0


def test_refused(tmp_path):
  car = FakeCar(accepts=False)
  assert t.run(car, "silence", str(tmp_path)) == 0
  assert report(tmp_path)["accepted"] is False
  assert not car.extended


@pytest.mark.parametrize("kw", [{"gear": 4}, {"gear": 2}, {"speed": 1}])
def test_refuses_to_start_unless_parked(tmp_path, kw):
  car = FakeCar(**kw)
  assert t.run(car, "silence", str(tmp_path)) == 2
  assert not car.sent


@pytest.mark.parametrize("kw", [{"park_until": 0.15}, {"roll_until": 0.15}, {"signal_after": 0.15}])
def test_restores_at_once_when_stopped(tmp_path, kw):
  car = FakeCar(**kw)
  t.run(car, "silence", str(tmp_path))
  assert report(tmp_path)["restore_confirmed"]
  assert not car.silent
  assert car.max_silence < 0.3


def test_closed_window_still_restores(tmp_path, monkeypatch):
  car = FakeCar()

  def broken(*args, **kwargs):
    raise BrokenPipeError
  monkeypatch.setattr("builtins.print", broken)
  assert t.run(car, "silence", str(tmp_path)) == 0
  assert not car.silent


def test_restore_message_fails_but_session_times_out(tmp_path):
  car = FakeCar(deaf=True)
  t.run(car, "silence", str(tmp_path))
  assert report(tmp_path)["restore_confirmed"] is False
  assert not car.silent


@pytest.mark.parametrize("kw,problem", [
  ({"stays_silent": True}, "is missing"),
  ({"fault_after": True}, "fault: emergency braking changed"),
  ({"new_code": 0x09}, "failing right now"),
])
def test_fails_when_not_back_to_normal(tmp_path, capsys, kw, problem):
  assert t.run(FakeCar(**kw), "silence", str(tmp_path)) == 1
  assert any(problem in p for p in report(tmp_path)["problems"])
  assert "DON'T DRIVE" in capsys.readouterr().out


def test_stored_code_is_reported(tmp_path, capsys):
  assert t.run(FakeCar(new_code=0x08), "silence", str(tmp_path)) == 0
  assert "driving-assist computer: c12345 (stored)" in capsys.readouterr().out


def test_panda_unplugged(tmp_path, capsys):
  assert t.run(FakeCar(unplug_after=0.15), "silence", str(tmp_path)) == 1
  assert "DON'T DRIVE" in capsys.readouterr().out


def test_check_without_earlier_test(tmp_path):
  assert t.run(FakeCar(), "check", str(tmp_path)) == 1
