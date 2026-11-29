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


def test_segment_list_click_scrolls_to_player_without_changing_auto_advance():
  template = TEMPLATE.read_text(encoding="utf-8")
  assert 'id="videoPlayerContainer"' in template
  click_handler = template.split("document.querySelectorAll('a[data-clip-link]').forEach")[1].split("prevButton.addEventListener")[0]
  assert "switchSegment(index);" in click_handler
  assert "requestAnimationFrame(() => {" in click_handler
  assert "scrollIntoView({" in click_handler
  assert "behavior: reduceMotion ? 'auto' : 'smooth'" in click_handler
  assert "block: 'start'" in click_handler
  # Previous/next buttons and auto-advance keep the existing scrolling position.
  switch_handler = template.split("function switchSegment(index)")[1].split("function changeSegment")[0]
  assert "scrollIntoView" not in switch_handler
  auto_handler = template.split("video.addEventListener('ended'")[1].split("});")[0]
  assert "scrollIntoView" not in auto_handler
