"""Classify recorded ECU responses for offline review only; no CAN output."""
from dataclasses import dataclass
from enum import Enum


class Reply(Enum):
  ACCEPTED = "accepted"
  REFUSED = "refused"
  NO_RESPONSE = "no_response"
  UNKNOWN = "unknown"


class Stream(Enum):
  QUIET = "quiet"
  ACTIVE = "active"
  UNKNOWN = "unknown"


@dataclass(frozen=True)
class Evidence:
  reply: Reply
  stream: Stream
  fresh: bool
  physical_source_verified: bool
  bus_healthy: bool


def classify_record(evidence: Evidence) -> str:
  """Return a diagnostic label, never permission to transmit."""
  if not (evidence.fresh and evidence.physical_source_verified and evidence.bus_healthy):
    return "invalid_evidence"
  if evidence.reply is Reply.ACCEPTED and evidence.stream is Stream.QUIET:
    return "handover_observed"
  if evidence.reply is Reply.REFUSED and evidence.stream is Stream.ACTIVE:
    return "refusal_stock_active"
  if evidence.reply is Reply.NO_RESPONSE and evidence.stream is Stream.ACTIVE:
    return "no_response_stock_active"
  if evidence.reply is Reply.ACCEPTED and evidence.stream is Stream.ACTIVE:
    return "accepted_stock_still_active"
  return "inconclusive"
