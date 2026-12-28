"""When the car ahead of the lead gets its red mark. Both driving screens ask here."""
LEAD_TWO_SOURCE = 2  # LongitudinalPlanSource.lead1 is radarState.leadTwo; lead0 (1) is the lead itself
SLOWING_ACCEL = -0.3  # m/s2, about 1 km/h per second. Less than this is normal speed keeping.


def second_lead_slows(sm) -> bool:
  """openpilot drives the speed, leadTwo sets it, and the plan slows the car down."""
  plan = sm["longitudinalPlan"]
  return bool(sm.alive["longitudinalPlan"] and sm["carControl"].longActive
              and int(plan.longitudinalPlanSource.raw) == LEAD_TWO_SOURCE and plan.aTarget <= SLOWING_ACCEL)
