"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from openpilot.cereal import custom
from opendbc.car.car_helpers import interfaces
from opendbc.car.hyundai.values import CAR as HYUNDAI
from opendbc.car.structs import car
from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.common.parameterized import parameterized
from openpilot.common.realtime import DT_CTRL, DT_MDL
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.car.cruise import VCruiseHelper
from openpilot.sunnypilot.selfdrive.car.intelligent_cruise_button_management.controller import IntelligentCruiseButtonManagement
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.common import Mode
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.speed_limit_assist import SpeedLimitAssist, \
  AUTO_RAISE_MANUAL_GUARD_PERIOD, PRE_ACTIVE_GUARD_PERIOD
from openpilot.sunnypilot.selfdrive.selfdrived.button_state_tracker import ButtonStateTracker
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP

ButtonEvent = car.CarState.ButtonEvent
ButtonType = car.CarState.ButtonEvent.Type
State = custom.LongitudinalPlanSP.SpeedLimit.AssistState
SendButtonState = custom.IntelligentCruiseButtonManagement.SendButtonState
EventNameSP = custom.OnroadEventSP.EventName

OFFSET = 10
ASK_TIME = PRE_ACTIVE_GUARD_PERIOD[False]
PLAN_FRAMES = round(DT_MDL / DT_CTRL)
PRESS_FRAMES = 40  # the stock cruise takes one press of the button manager every 0.4 s


class Drive:
  """Stock cruise, set speed logic, button manager and Speed Limit Assist in a closed loop, all speeds in mph"""

  def __init__(self, set_speed: int, limit: int | None):
    CarInterface = interfaces[HYUNDAI.HYUNDAI_PALISADE_LX3]
    CP = CarInterface.get_non_essential_params(HYUNDAI.HYUNDAI_PALISADE_LX3)
    CP_SP = CarInterface.get_non_essential_params_sp(CP, HYUNDAI.HYUNDAI_PALISADE_LX3)
    CP.openpilotLongitudinalControl = False
    CP.pcmCruise = True
    CP_SP.pcmCruiseSpeed = False

    self.sla = SpeedLimitAssist(CP, CP_SP)
    self.cruise = VCruiseHelper(CP, CP_SP)
    self.icbm = IntelligentCruiseButtonManagement(CP, CP_SP)
    self.icbm.cruise_button_timers = dict.fromkeys(self.icbm.cruise_button_timers, 0)
    self.cruise.enable_button_timers = dict.fromkeys(self.cruise.enable_button_timers, 0)
    self.tracker = ButtonStateTracker()
    self.events_sp = EventsSP()
    self.plan = custom.LongitudinalPlanSP.new_message()

    self.frame = 0
    self.engaged = False
    self.stock_set_speed = set_speed
    self.limit = limit
    self.limit_last = 0.
    self.states: list = []
    self.alerts: list = []

  @property
  def set_speed(self) -> int:
    return round(self.cruise.v_cruise_kph * CV.KPH_TO_MPH)

  def _step(self, buttons=()) -> None:
    CS = car.CarState.new_message()
    CS.vEgo = 40 * CV.MPH_TO_MS
    CS.cruiseState.available = True
    CS.cruiseState.enabled = self.engaged
    CS.cruiseState.speed = CS.cruiseState.speedCluster = self.stock_set_speed * CV.MPH_TO_MS
    CS.buttonEvents = [ButtonEvent(type=t, pressed=p) for t, p in buttons]
    CC = car.CarControl.new_message(enabled=self.engaged)

    self.tracker.update(CS)
    self.cruise.update_speed_limit_assist(False, self.plan)
    self.cruise.update_v_cruise(CS, self.engaged, False)

    if self.frame % PLAN_FRAMES == 0:
      self._plan()

    self.icbm.run(CS, CC, self.plan, False)
    if self.frame % PRESS_FRAMES == 0:
      self.stock_set_speed += {SendButtonState.increase: 1, SendButtonState.decrease: -1}.get(self.icbm.cruise_button, 0)
    self.frame += 1

  def _plan(self) -> None:
    limit = (self.limit or 0) * CV.MPH_TO_MS
    if limit > 0:
      self.limit_last = limit + OFFSET * CV.MPH_TO_MS

    self.events_sp.clear()
    self.sla.update_buttons(self.tracker.release_toggle)
    self.sla.update(self.engaged, False, 40 * CV.MPH_TO_MS, 0., self.cruise.v_cruise_cluster_kph * CV.KPH_TO_MS,
                    limit, self.limit_last, self.limit_last > 0, 0., self.events_sp)

    self.plan = custom.LongitudinalPlanSP.new_message()
    self.plan.vTarget = float(min(self.cruise.v_cruise_kph * CV.KPH_TO_MS, self.sla.output_v_target))
    self.plan.speedLimit.resolver.speedLimitValid = limit > 0
    self.plan.speedLimit.resolver.speedLimitLastValid = self.limit_last > 0
    self.plan.speedLimit.resolver.speedLimitFinalLast = self.limit_last
    self.plan.speedLimit.assist.state = self.sla.state
    self.states.append(self.sla.state)
    self.alerts += [e for e in self.events_sp.names if e in (EventNameSP.speedLimitChanged, EventNameSP.speedLimitActive)]

  def run(self, seconds: float) -> None:
    self.states.clear()
    self.alerts.clear()
    for _ in range(round(seconds / DT_CTRL)):
      self._step()

  def press(self, button, times: int = 1) -> None:
    for _ in range(times):
      self._step([(button, True)])
      for _ in range(9):
        self._step()
      # the stock cruise moves on the driver's press as well
      self.stock_set_speed += 1 if button == ButtonType.accelCruise else -1
      self._step([(button, False)])
      for _ in range(9):
        self._step()

  def asked(self) -> bool:
    return State.preActive in self.states

  def settle(self) -> None:
    """engage and get past the question and the guard that follow it"""
    self.engaged = True
    self.run(AUTO_RAISE_MANUAL_GUARD_PERIOD + ASK_TIME + 1)


class TestSpeedLimitAutoRaise(OpenpilotTestCase):
  def setup_method(self):
    self.params = Params()
    self.params.put("SpeedLimitMode", int(Mode.assist), block=True)
    self.params.put_bool("IsMetric", False, block=True)
    self.params.put_bool("SpeedLimitAutoRaise", True, block=True)
    self.params.remove("SpeedLimitAutoLower")

  def _drive(self, set_speed: int, limit: int | None) -> Drive:
    drive = Drive(set_speed, limit)
    drive.settle()
    assert drive.set_speed == drive.stock_set_speed == set_speed
    return drive

  @parameterized.expand([
    (35, 25, 35),  # under the 50 mph confirm threshold
    (45, 35, 45),  # across it
    (65, 55, 65),  # over it
    (45, 35, 50),  # exactly 15 mph
    (40, 35, 45),  # the set speed was below the old limit + offset, 15 mph
  ])
  def test_higher_limit_raises_without_asking(self, set_speed, limit, new_limit):
    drive = self._drive(set_speed, limit)
    drive.limit = new_limit
    drive.run(8)
    assert not drive.asked()
    assert drive.set_speed == drive.stock_set_speed == new_limit + OFFSET
    assert drive.sla.state == State.active
    assert len(drive.alerts) == 1  # one chime per raise

  @parameterized.expand([
    (35, 25, 45),  # 20 mph
    (45, 35, 51),  # 16 mph
    (70, 60, 80),
  ])
  def test_large_increase_asks(self, set_speed, limit, new_limit):
    drive = self._drive(set_speed, limit)
    drive.limit = new_limit
    drive.run(1)
    assert drive.sla.state == State.preActive
    drive.run(ASK_TIME + 1)
    assert drive.sla.state == State.inactive
    assert drive.set_speed == drive.stock_set_speed == set_speed

  def test_large_increase_confirmed(self):
    drive = self._drive(35, 25)
    drive.limit = 45
    drive.run(1)
    drive.press(ButtonType.accelCruise)
    drive.run(10)
    assert drive.set_speed == drive.stock_set_speed == 55

  @parameterized.expand([
    (45, 35, 25),
    (65, 55, 45),
    (75, 65, 55),  # stock behavior lowers this one by itself
    (80, 70, 65),
  ])
  def test_lower_limit_always_asks(self, set_speed, limit, new_limit):
    drive = self._drive(set_speed, limit)
    drive.limit = new_limit
    drive.run(1)
    assert drive.sla.state == State.preActive
    assert drive.set_speed == drive.stock_set_speed == set_speed

    # ignored: the set speed stays
    drive.run(ASK_TIME + 1)
    assert drive.sla.state == State.inactive
    assert drive.set_speed == drive.stock_set_speed == set_speed

  def test_lower_limit_confirmed(self):
    drive = self._drive(75, 65)
    drive.limit = 55
    drive.run(1)
    drive.press(ButtonType.decelCruise)
    drive.run(8)
    assert drive.set_speed == drive.stock_set_speed == 65
    assert drive.sla.state == State.active

  def test_new_limit_while_asking(self):
    drive = self._drive(45, 35)
    drive.limit = 25
    drive.run(1)
    assert drive.sla.state == State.preActive
    drive.limit = 45
    drive.run(6)
    assert not drive.asked()
    assert drive.set_speed == drive.stock_set_speed == 55

  # case: I changed the set speed myself just before the limit changed

  def test_manual_change_just_before_higher_limit_asks(self):
    drive = self._drive(45, 35)
    drive.press(ButtonType.decelCruise, times=3)
    drive.limit = 45
    drive.run(1)
    assert drive.sla.state == State.preActive
    drive.run(ASK_TIME + 1)
    assert drive.set_speed == drive.stock_set_speed == 42

  def test_manual_change_just_before_lower_limit_is_not_an_answer(self):
    drive = self._drive(45, 35)
    drive.press(ButtonType.decelCruise)
    drive.limit = 25
    drive.run(0.1)
    assert drive.sla.state == State.preActive
    drive.run(ASK_TIME + 1)
    assert drive.set_speed == drive.stock_set_speed == 44

  def test_manual_change_long_before_higher_limit_raises(self):
    drive = self._drive(45, 35)
    drive.press(ButtonType.decelCruise, times=3)
    drive.run(AUTO_RAISE_MANUAL_GUARD_PERIOD + 1)
    assert drive.set_speed == 42
    drive.limit = 45
    drive.run(8)
    assert not drive.asked()
    assert drive.set_speed == drive.stock_set_speed == 55

  def test_manual_change_after_raise_is_kept(self):
    drive = self._drive(45, 35)
    drive.limit = 45
    drive.run(8)
    drive.press(ButtonType.decelCruise, times=5)
    drive.run(20)
    assert drive.set_speed == drive.stock_set_speed == 50

  def test_back_to_back_raises(self):
    """our own raise does not count as a manual change"""
    drive = self._drive(35, 25)
    drive.limit = 35
    drive.run(2)
    drive.limit = 45
    drive.run(8)
    assert not drive.asked()
    assert drive.set_speed == drive.stock_set_speed == 55

  # case: the limit disappears and comes back

  @parameterized.expand([(45,), (42,)])
  def test_limit_disappears_and_returns_the_same(self, set_speed):
    drive = self._drive(set_speed, 35)
    for limit in (None, 35):
      drive.limit = limit
      drive.run(3)
      assert not drive.asked()
      assert not drive.alerts
      assert drive.set_speed == drive.stock_set_speed == set_speed

  def test_limit_returns_higher(self):
    drive = self._drive(45, 35)
    drive.limit = None
    drive.run(3)
    drive.limit = 45
    drive.run(8)
    assert not drive.asked()
    assert drive.set_speed == drive.stock_set_speed == 55

  def test_limit_returns_lower(self):
    drive = self._drive(45, 35)
    drive.limit = None
    drive.run(3)
    drive.limit = 25
    drive.run(1)
    assert drive.sla.state == State.preActive
    assert drive.set_speed == 45

  # case: cruise was just turned on

  @parameterized.expand([(35,), (55,)])
  def test_engaging_asks(self, set_speed):
    """the set speed was only just picked: neither raise nor lower it without an answer"""
    drive = Drive(set_speed, 35)
    drive.run(1)
    drive.engaged = True
    drive.run(1)
    assert drive.sla.state == State.preActive
    drive.run(ASK_TIME + 5)
    assert drive.sla.state == State.inactive
    assert drive.set_speed == drive.stock_set_speed == set_speed

  def test_button_that_engaged_is_not_an_answer(self):
    drive = Drive(55, 35)
    drive.run(1)
    drive._step([(ButtonType.decelCruise, True)])
    drive.engaged = True
    for _ in range(30):
      drive._step()
    drive._step([(ButtonType.decelCruise, False)])
    drive.run(ASK_TIME + 3)
    assert drive.asked()
    assert drive.set_speed == drive.stock_set_speed == 55

  def test_limit_changes_right_after_engaging_asks(self):
    drive = Drive(45, 35)
    drive.engaged = True
    drive.run(2)
    drive.limit = 45
    drive.run(1)
    assert drive.sla.state == State.preActive
    assert drive.set_speed == 45

  def test_first_limit_after_engaging(self):
    drive = self._drive(45, None)
    drive.limit = 45
    drive.run(8)
    assert not drive.asked()
    assert drive.set_speed == drive.stock_set_speed == 55

  def test_disengaged_does_nothing(self):
    drive = self._drive(45, 35)
    drive.engaged = False
    drive.run(1)
    drive.limit = 45
    drive.run(3)
    assert drive.sla.state == State.disabled
    assert drive.stock_set_speed == 45

  # toggle

  def test_off_by_default(self):
    self.params.remove("SpeedLimitAutoRaise")
    drive = self._drive(45, 35)
    assert not drive.sla.auto_raise
    drive.limit = 45
    drive.run(1)
    assert drive.sla.state == State.preActive
    drive.run(ASK_TIME + 1)
    assert drive.set_speed == drive.stock_set_speed == 45

  @parameterized.expand([
    (45, 35, 25),
    (75, 65, 50),  # exactly 15 mph
  ])
  def test_auto_lower(self, set_speed, limit, new_limit):
    self.params.put_bool("SpeedLimitAutoLower", True, block=True)
    drive = self._drive(set_speed, limit)
    drive.limit = new_limit
    drive.run(10)
    assert not drive.asked()
    assert drive.set_speed == drive.stock_set_speed == new_limit + OFFSET
    assert len(drive.alerts) == 1

  def test_auto_lower_large_decrease_asks(self):
    self.params.put_bool("SpeedLimitAutoLower", True, block=True)
    drive = self._drive(75, 65)
    drive.limit = 49
    drive.run(ASK_TIME + 1)
    assert drive.asked()
    assert drive.set_speed == drive.stock_set_speed == 75

  def test_auto_lower_after_manual_change_asks(self):
    self.params.put_bool("SpeedLimitAutoLower", True, block=True)
    drive = self._drive(45, 35)
    drive.press(ButtonType.accelCruise, times=3)
    drive.limit = 25
    drive.run(ASK_TIME + 1)
    assert drive.asked()
    assert drive.set_speed == drive.stock_set_speed == 48

  def test_auto_lower_needs_auto_raise(self):
    self.params.put_bool("SpeedLimitAutoRaise", False, block=True)
    self.params.put_bool("SpeedLimitAutoLower", True, block=True)
    drive = self._drive(45, 35)
    drive.limit = 25
    drive.run(ASK_TIME + 1)
    assert drive.asked()
    assert drive.set_speed == drive.stock_set_speed == 45

  def test_metric_threshold(self):
    self.params.put_bool("IsMetric", True, block=True)
    drive = Drive(45, 35)
    for increase, state in ((25, State.active), (26, State.preActive)):
      drive.sla.state = State.inactive
      drive.sla.manual_set_speed_timer = 0
      drive.sla.is_metric = True
      drive.sla.v_cruise_cluster_conv = 60
      drive.sla.target_set_speed_conv = 60 + increase
      drive.sla._update_auto_raise_new_limit()
      assert drive.sla.state == state
