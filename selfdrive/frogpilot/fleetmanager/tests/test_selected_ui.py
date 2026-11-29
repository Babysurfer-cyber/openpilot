"""Static checks for Fleet Manager selected-download controls and playback overlay."""
from pathlib import Path


TEMPLATE = Path(__file__).resolve().parents[1] / "templates" / "route.html"


def test_current_video_segment_label_updates_on_clip_switch():
  template = TEMPLATE.read_text(encoding="utf-8")
  assert 'id="videoSegmentLabel"' in template
  assert "document.getElementById('videoSegmentLabel').textContent" in template
  assert "function showSegment()" in template
  assert "function switchSegment(index)" in template
  assert "showSegment();" in template
  assert "video.addEventListener('ended'" in template


def test_batch_download_uses_checked_segments_and_streaming_post():
  template = TEMPLATE.read_text(encoding="utf-8")
  for media in ("rlog", "qcamera", "fcamera", "dcamera", "ecamera", "all"):
    assert f'data-selected-download="{media}"' in template
  assert "document.querySelectorAll('.segment-checkbox:checked')" in template
  assert "form.method = 'POST';" in template
  assert "input.name = 'segments';" in template
  assert "form.submit();" in template
  assert "response.blob()" not in template.split("function downloadSelectedSegments(kind)")[1].split("function getFolderInfo")[0]
