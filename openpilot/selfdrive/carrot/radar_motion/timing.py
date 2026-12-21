"""Distance alignment policy, separate from radar ego-history compensation."""


def front_radar_distance_delay_s(car_params) -> float:
  """Return extra distance projection; publication-to-camera skew is separate.

  ms-xy1.0: the EV6 HDA2 build drops the Volkswagen MEB zero-delay exception,
  so every front radar uses CP.radarDelay.
  """
  return max(0.0, float(car_params.radarDelay))
