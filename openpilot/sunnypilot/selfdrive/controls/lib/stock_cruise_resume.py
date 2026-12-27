"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

# On cars that keep their stock cruise (no openpilot longitudinal), longitudinalPlan.shouldStop does one thing: it gates
# CC.cruiseControl.resume in controlsd, the request that makes the car interface press RES when the stock cruise is
# holding the car at a standstill behind a lead.
#
# Since the planner started taking the driving model's own stop flag for every car, that flag holds the request back
# for as long as the car itself is stationary. On route 69fb86b6677ce882/00000299--c36a67ba8e (2026 Palisade, stock
# SCC) the model kept shouldStop true while the lead pulled away to 18 m at 2.5 m/s, at both stops of the drive, and
# only released it after the driver had pressed the gas (491.0 s) or RES+ (564.2 s) and the car was already rolling.
# The resume request never went out. Before that planner change the same car resumed on its own (routes
# 69fb86b6677ce882/00000037--c6c04f2038 and /0000020f--b70c2d26da).
#
# The model's flag answers "should openpilot's own longitudinal control hold the car", which is not the question
# here: the stock cruise holds the car, keeps doing its own lead following after the press, and a RES press is all
# openpilot contributes. So for these cars the decision goes back to the lead-following plan and the cruise law, as
# it was, with one addition: there has to be a tracked lead that is actually moving away. Without one (the lead
# turned off, was lost, or something else is in front) the car stays put and the driver decides.

STANDSTILL_SPEED = 0.3  # m/s, the same threshold drive_helpers.should_stop uses
MIN_LEAD_SPEED = 0.3    # m/s; the leads on route 00000299 read under 0.1 while stopped and 0.5-0.8 as they set off


def stock_cruise_should_stop(v_ego: float, mpc_should_stop: bool, cruise_should_stop: bool,
                             lead_present: bool, v_lead: float) -> bool:
  lead_moving_away = lead_present and v_lead > MIN_LEAD_SPEED
  return bool(mpc_should_stop or cruise_should_stop or (v_ego < STANDSTILL_SPEED and not lead_moving_away))
