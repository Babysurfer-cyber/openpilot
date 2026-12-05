"""Offline display report. No vehicle access, commands, or authorization."""
from dataclasses import dataclass

from tools.lib.ev6_ecu_path_review import Evidence, Reply, Stream
from tools.lib.ev6_lamp_observation import LampObservation, LampReport, ReviewSettings, review_lamps


@dataclass(frozen=True)
class OfflineReport:
  status: str
  evidence_quality: str = "unknown"
  lamps: LampReport = LampReport("unavailable")


def build_report(settings: ReviewSettings, evidence: Evidence, observation: LampObservation) -> OfflineReport:
  """Display evidence quality and lamp observations independently; no control decisions."""
  if settings.report_enabled is not True:
    return OfflineReport("disabled")
  valid = (isinstance(evidence, Evidence) and isinstance(evidence.reply, Reply)
           and isinstance(evidence.stream, Stream)
           and all(value is True for value in (evidence.fresh, evidence.physical_source_verified, evidence.bus_healthy)))
  lamps = review_lamps(settings, observation) if isinstance(observation, LampObservation) else LampReport("invalid_observation")
  quality = "record_valid" if valid else "invalid_evidence"
  status = "observed" if valid and lamps.status == "observed" else "incomplete"
  return OfflineReport(status, quality, lamps)
