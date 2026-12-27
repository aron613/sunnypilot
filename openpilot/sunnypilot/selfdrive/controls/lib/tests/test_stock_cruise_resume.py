"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from openpilot.sunnypilot.selfdrive.controls.lib.stock_cruise_resume import stock_cruise_should_stop, MIN_LEAD_SPEED


class TestStockCruiseShouldStop:
  def test_releases_when_the_lead_pulls_away(self):
    # route 00000299 at 487 s: stopped, lead 8 m ahead at 0.9 m/s, the lead-following plan asking for acceleration
    assert not stock_cruise_should_stop(0.0, False, False, True, 0.94)

  def test_holds_while_the_lead_is_stopped(self):
    assert stock_cruise_should_stop(0.0, False, False, True, 0.0)
    assert stock_cruise_should_stop(0.0, False, False, True, MIN_LEAD_SPEED)  # not strictly above the threshold

  def test_holds_without_a_lead(self):
    # the lead turned off or was lost: never set off on our own, whatever the plan says
    assert stock_cruise_should_stop(0.0, False, False, False, 0.0)
    assert stock_cruise_should_stop(0.0, False, False, False, 5.0)

  def test_the_plan_can_still_hold(self):
    # a lead creeping forward is not enough if the lead-following plan or the cruise law still wants to stop
    assert stock_cruise_should_stop(0.0, True, False, True, 1.0)
    assert stock_cruise_should_stop(0.0, False, True, True, 1.0)

  def test_no_effect_while_moving(self):
    # above standstill speed the lead condition does not apply, so nothing changes while driving
    for lead_present, v_lead in ((False, 0.0), (True, 0.0), (True, 10.0)):
      assert not stock_cruise_should_stop(5.0, False, False, lead_present, v_lead)

  def test_reverse_creep_is_standstill(self):
    assert stock_cruise_should_stop(-0.05, False, False, False, 0.0)
