"""The "wip" settings category: features under test, kept apart from the released settings.

The settings page (carrot_server / server/core.py and web/js/app_pages.js) builds its group buttons from
carrot_settings.json in first-seen order and labels them with group / egroup / cgroup.
"""

import json
import re
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
WIP = 'wip'


def settings():
  return json.loads((REPO / 'selfdrive/carrot_settings.json').read_text(encoding='utf-8'))


def group_order(data):
  order = []
  for item in data['params']:
    if item['group'] not in order:
      order.append(item['group'])
  return order


def test_wip_is_the_last_category_and_keeps_the_existing_order():
  order = group_order(settings())
  assert order[-1] == WIP
  assert order.count(WIP) == 1
  assert order[:2] == ['ATC · 자동회전', 'ATC · 순정내비']


def test_wip_items_are_complete_and_registered():
  data = settings()
  items = [item for item in data['params'] if item['group'] == WIP]
  assert 'VehicleNaviHighwayFork' in {item['name'] for item in items}
  source = (REPO / 'common/params_keys.h').read_text(encoding='utf-8')
  for item in items:
    assert (item['egroup'], item['cgroup']) == (WIP, WIP)
    for key in ('title', 'descr', 'etitle', 'edescr', 'ctitle', 'cdescr'):
      assert item[key].strip(), (item['name'], key)
    assert item['min'] <= item['default'] <= item['max']
    assert re.search(rf'\{{"{item["name"]}", \{{PERSISTENT, ', source), item['name']
  # wip items are contiguous at the end of the list, so the page shows them as one group.
  names = [item['name'] for item in data['params']]
  assert names[-len(items):] == [item['name'] for item in items]


def test_settings_page_lists_the_wip_group():
  core = pytest.importorskip('openpilot.selfdrive.carrot.server.core')
  groups, by_name, groups_list = core._group_index(settings())
  assert groups_list[-1] == {'group': WIP, 'egroup': WIP, 'cgroup': WIP, 'count': len(groups[WIP])}
  assert by_name['VehicleNaviHighwayFork']['group'] == WIP
