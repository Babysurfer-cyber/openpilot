# 당근내비 전방 돌발정보 HUD

대상: `ms-xy-radar3` 브랜치, CarrotNM `v132-traffic-events.1` 이상.
표시 전용 기능입니다. ATC, 오토 모드, 자동 추월/복귀, 자동 차선변경, 혼잡도 감속, 신호 로직,
방향지시등 제어, panda safety 등 어떤 제어에도 쓰이지 않습니다.

## 데이터 경로

1. 네이버 안내 세션의 경로(`InternalRouteInfo.getAccidents()`)에 붙은 돌발정보
2. CarrotNM `io.carrot.naver.TrafficEvents`
   - 경로상 위치 확인, 경로를 따라 잰 거리, 지난 항목 제외
3. 기존 `navigation_status` JSON 항목 안의 `traffic_events` 객체
   - 새 V2 항목이 아니므로 28개 카탈로그는 그대로입니다.
4. `selfdrive/carrot/navi_traffic_events.py`
   - 검증, 분류, 중복 제거, 상태 변화 로그
5. cereal `carrotNavi.trafficEvents`
   - 모든 메시지가 rlog에 기록됩니다.
6. `selfdrive/ui/carrot.cc`의 `TrafficEventDrawer`
   - 유지 규칙은 `traffic_event_hud.h`, 그리기는 `traffic_event_hud_draw.h`에 있습니다.

### 어떤 돌발정보가 오는가

**목적지 안내 (`path: "route"`)**
- 네이버 경로 서버가 경로 구간(section)에 붙여 준 돌발정보만 씁니다.
  - 경로에 붙어 있으므로 다른 도로나 반대 차로의 항목은 처음부터 빠집니다.
- 재탐색하면 새 경로의 목록으로 다시 계산합니다.

**안심주행 (`path: "safe"`)**
- 네이버의 `StraightRouteGenerator`가 예측 도로의 링크(std link id / tile link)와
  지도 돌발정보 요약(`TrafficEventSummary`)을 맞춰 붙인 항목만 씁니다.
  - GPS 직선거리로 고르지 않습니다.
  - 예측 경로에 붙지 않은 지도 표시용 돌발정보는 쓰지 않습니다.
- 이 항목은 `SafeGuidanceSession`이 `TrafficEventRepository` 상세 정보로 보강합니다.
  - 보강되는 값: 갱신 시각, 이름, 설명
- 순정내비에 목적지가 있어도 당근내비가 안심주행이면 이 경로로 동작합니다.

### 수집기(APK)가 빼는 항목

| 경우 | 처리 |
|---|---|
| 업데이트 시각 0 (네이버 안내도 쓰지 않는 미확인 항목) | `unverified` 개수만 기록 |
| 종료 시각이 지난 항목 | `expired` |
| 경로 인덱스가 잘못됐거나 자기 구간에서 100 m 넘게 떨어진 항목 | `off_path` |
| 차량보다 뒤 (경로 거리 < 0) | `passed` |
| 같은 id가 여러 번 | 가장 가까운 것 하나 |

- 결과는 가까운 순서로 최대 10개입니다.
- 거리는 경로를 따라 잽니다.
  - 차량 위치와 항목 위치를 각각 경로에 투영한 뒤, 두 점 사이의 경로 길이를 씁니다.
  - 유턴하는 경로에서도 직선거리가 아닌 경로 거리가 나옵니다.

## 전송 명세: `navigation_status.traffic_events`

### 정상 목록
```json
{"version": 1, "source": "naver_route_accidents", "path": "route", "valid": true, "reason": "ok",
 "on_path_total": 9, "ahead_total": 4, "passed": 1, "unverified": 1, "expired": 1, "off_path": 1,
 "events": [{"event_id": 101, "event_code": 1, "event_sub_code": 0, "restriction": 0, "grade": 2,
             "distance_m": 700, "section_length_m": 50, "lat": 37.50003, "lon": 127.01360,
             "event_code_name": "사고", "road_name": "…", "description": "…",
             "update_time_ms": 1765599940000}],
 "collector": "v132-traffic-events.1"}
```

### 무효
```json
{"version": 1, "source": "…", "path": "route", "valid": false, "reason": "route_off", "events": [], "collector": "…"}
```

### 목록 필드

| 필드 | 형식 | 설명 |
|---|---|---|
| `version` | int | 1. 다른 값이면 브랜치가 무시합니다 (`unsupported_version`). |
| `source` | str | `naver_route_accidents` (목적지 안내), `naver_safe_path_accidents` (안심주행) |
| `path` | str | `route` 또는 `safe` |
| `valid` | bool | 현재 경로 기준으로 확인된 목록이면 true. 빈 목록이어도 true일 수 있습니다 (해제). |
| `reason` | str | `ok`, 또는 무효 이유 (아래 표 참고) |
| `on_path_total`, `ahead_total`, `passed`, `unverified`, `expired`, `off_path`, `broken` | int | 진단용 개수 |
| `events` | list | 전방 항목, 가까운 순, 최대 10개 |
| `collector` | str | 수집기 버전 |

### `events` 항목 필드

| 필드 | 출처 (네이버) | 없을 때 |
|---|---|---|
| `event_id` | `getAccidentId()` | 항상 있음 |
| `event_code`, `event_sub_code` | `EventCode` / `EventSubCode` `.getValue()` | 항상 있음 |
| `restriction` | `Restriction` (0 NONE, 1 RESTRICT) | 항상 있음 |
| `grade` | `AccidentGrade` (-1, 0 재난, 1~4) | 항상 있음 |
| `distance_m` | 경로 거리 (수집기 계산) | 항상 있음 |
| `lat`, `lon` | `getProjectionLocation()` 또는 `getLocation()` | 항상 있음 |
| `section_length_m` | `getSectionLength` | 1 m 미만이면 보내지 않음 |
| `event_code_name`, `event_sub_code_name`, `road_name`, `title`, `description` | 같은 이름의 getter | 비어 있으면 보내지 않음 (160자 제한) |
| `update_time_ms`, `start_time_ms`, `end_time_ms` | `TimeInterval` (epoch ms) | 0 이하이면 보내지 않음 |

수집할 수 없는 값은 보내지 않습니다. 브랜치는 그 값을 0이나 빈 문자열로 둡니다. 임의의 값을 채우지 않습니다.

### 무효 이유

| reason | 뜻 | HUD |
|---|---|---|
| `not_guiding` | 안내 중이 아님 | 즉시 숨김 |
| `route_off` | 경로 이탈 / 재탐색 중 (`DrivingStatus.RouteOff`) | 즉시 숨김 |
| `no_position` | 현재 위치 없음 | 최대 2초 유지 |
| `no_path`, `bad_path` | 경로 정보 없음 / 좌표 오류 | 최대 2초 유지 |
| `vehicle_off_path` | 차량이 경로에서 50 m 넘게 떨어짐 | 최대 2초 유지 |
| `error` | 수집 중 예외 (기존 처리는 계속 진행) | 최대 2초 유지 |

브랜치에서 추가하는 이유는 다음과 같습니다. 이 경우에는 즉시 숨깁니다.
- `not_received`: 구 APK
- `no_status`: `navigation_status` 없음 / 만료
- `unsupported_version`, `malformed`
- `status_inactive`: 같은 레코드가 안내 중 아님 / 경로 이탈이라고 함
- `no_real_gps`: 모의 주행

### 호환성
- **구 APK + 새 브랜치:** `traffic_events`가 없으므로 `received=false`가 됩니다. HUD를 그리지 않고, 다른 기능은 그대로입니다.
- **새 APK + 구 브랜치:** 구 브랜치는 `navigation_status`의 모르는 필드를 무시합니다.
- **cereal:** `CarrotNaviState`의 끝에 필드 `@16`을 추가했습니다. 기존 필드 번호는 바뀌지 않습니다.

## 분류: 네이버 코드 → HUD

네이버 지도 앱의 아이콘 규칙(`TrafficEvent.getIconType`, classes7)을 따릅니다.
1. 대중교통 공지 코드를 먼저 봅니다.
2. 다음으로 통제(restriction) 여부를 봅니다.
3. 마지막으로 EventCode를 봅니다.

`selfdrive/carrot/navi_traffic_events.py`의 `category_for`가 이 규칙을 구현합니다.

| 조건 | 네이버 지도 아이콘 | SDK AccidentType | HUD |
|---|---|---|---|
| EventCode 6 NonStop, 7 Suspension, 8 TemporaryShutdown, 9 Delay, 11 TEMPORARY_DETOUR | Warning | – | 기타 |
| `restriction == 1` (위 코드 제외) | Restricted | Restricted (5) | **통제** |
| 1 Accident | Accident | Accident (1) | **사고** |
| 2 Construction | Construction | Construction (2) | **공사** |
| 3 Weather | Warning | Disaster (3) | **재난** |
| 4 Ceremony | Warning | Ceremony (4) | **행사** |
| 5 Regulation | Warning | Restricted (5) | **통제** |
| 10 Disaster | 하위 코드별 재난 아이콘: 1 침수, 2 댐 방류, 3 산불, 26 지진, 27 태풍, 28 호우, 29 대설, 30 홍수, 31 산사태 | Disaster (3) | **재난** |
| 0 Undefined, 99 Extra, 그 밖 | Warning | Undefined (-1) | 기타 |

- 통제와 사고가 겹쳐 도로가 막힌 경우 (사고 + restriction=1), 네이버 아이콘과 같이 **통제**로 표시합니다.
- 원래 코드와 이름은 `eventCode`, `eventCodeName`으로 함께 기록됩니다.

## HUD

### 위치
- **안심주행과 순정내비 ATC:** 순정내비 ATC 박스(20, 116, 330×150) 오른쪽 12 px에 놓입니다.
  - 크기는 270×150이고, 위쪽과 높이가 ATC 박스와 같습니다.
  - ATC 박스나 안심주행 경로바가 없어도 같은 자리를 지킵니다.
- **목적지 안내 (당근내비 TBT 패널):** 패널(20, 24, 640×253) 오른쪽 12 px에 위쪽을 맞춰 놓입니다.
  - 현재 속도 숫자와 16 px 이상 떨어지도록 폭을 줄입니다 (2160 px 화면에서 250 px).
- 폭이 1200 px 미만이거나 230 px 넘게 확보되지 않으면 그리지 않습니다.
  - 해당 경우: 분할화면, 전체 높이 TBT 패널
- 기존 HUD의 위치와 크기는 바꾸지 않았습니다.

### 내용
- 아이콘(84 px), 한국어 유형 이름, 거리를 표시합니다.
- 거리 형식
  - 1 km 미만: `850 m` (10 m 단위)
  - 1 km 이상: `1.5 km`
  - 야드파운드 설정: `ft` / `mi`
- 글자가 넘치면 글자 크기만 줄입니다 (최소 30 px).
- 아이콘과 색상

| 유형 | 아이콘 | 색 |
|---|---|---|
| 사고 | 경고 삼각형 | 빨강 |
| 공사 | 공사 콘 | 주황 |
| 행사 | 깃발 | 파랑 |
| 통제 | 진입금지 | 빨강 |
| 재난 | 마름모 경고 | 주황 |
| 기타 | 원형 주의 | 노랑 |

### 표시 규칙
- 가장 가까운 유효 항목 하나만 표시합니다.
- 다음 목록이 오기 전까지는 vEgo로 거리를 줄여 갑니다 (최대 3초).
  - 안심주행 경로바가 흐르는 방식과 같습니다.
  - 새 목록이 30 m 미만으로 늘면 측정 보정으로 보고 숫자를 올리지 않습니다. 깜빡임과 숫자 되돌림을 막기 위해서입니다.
- 사라지는 경우
  - 해제 (`valid` 이고 빈 목록)
  - 경로 이탈, 안내 종료, 모의 주행
  - `navigation_status`가 3초 넘게 갱신되지 않음
  - 연결 끊김
- 짧은 위치/경로 오류(`transient`)는 마지막 항목을 최대 2초 유지합니다.
- 지나간 항목
  - 외삽 거리로 20 m 넘게 지나면 숨깁니다.
  - 다음 목록이 늦게 와도 300 m 이내의 같은 id는 다시 띄우지 않습니다.
- 더 가까운 새 항목이 생기면 그 항목으로 바꿉니다.
- ATC 독립성
  - ATC HUD가 그려지든 숨겨지든, ATC가 꺼져 있든 (LFA 길게 누름) 똑같이 동작합니다.
  - HUD는 `carrotNavi.trafficEvents`와 vEgo만 읽고 아무것도 보내지 않습니다.
  - `test_traffic_event_hud.cc`가 소스에서 이 조건을 확인합니다.

## 로그
- **rlog:** `carrotNavi.trafficEvents`가 모든 메시지에 기록됩니다.
  - 유효 여부, 이유, 경로/안심 구분, 항목별 id/유형/거리/좌표/갱신 시각, 진단 개수가 들어 있습니다.
- **cloudlog `carrot_navi_traffic_events`:** 상태가 바뀔 때만 기록합니다.
  - 바뀌는 상태: 유효 여부, 이유, 경로, 가장 가까운 id·유형, 개수. 거리만 바뀌면 기록하지 않습니다.
  - 필드: `received`, `valid`, `reason`, `path`, `count`, `event_id`, `category`, `distance_m`, `update_time_ms`, 진단 개수.
  - 사라진 항목에는 `removed_id`, `removal_reason`이 붙습니다.
    - `removal_reason` 값: `passed`, `cleared`, `new_event`, `route_off`, `mode_change`, `timeout`, `disconnect`, `reconnect`, 그 밖의 무효 이유
  - 좌표와 도로명은 기록하지 않습니다.
- **UI 로그 (`LOGW traffic_event_hud`):** HUD가 나타남/바뀜/사라짐일 때만 기록합니다.
  - 나타남/바뀜: id, 유형, 거리, 경로
  - 사라짐: 이유
- **APK 진단 로그** (CarrotNM 진단 로그 추출)
  - `traffic_events.state path=… valid=… reason=… n=… on_path=… nearest=id:code:dist`
    - 상태가 바뀔 때, 또는 30초마다
  - 카운터 `traffic_events.sent`

## 시험

| 시험 | 내용 |
|---|---|
| `selfdrive/carrot/tests/test_navi_traffic_events.py` | APK 하네스가 실제로 만든 JSON(`fixtures/traffic_events_collector_v1.jsonl`)으로 분류·검증·중복·로그·cereal 왕복 확인 |
| `selfdrive/carrot/tests/test_carrot_navi_protocol.py::test_traffic_events_ride_in_navigation_status_and_never_reach_control` | WebSocket → 수신기 → cereal. 구 APK 호환, 제어 파서 결과 불변 |
| `selfdrive/ui/tests/test_traffic_event_hud.cc` | 위치, 겹침, 거리 문자열, 유지/지남/전환, 깜빡임 없음, 아이콘, ATC 독립성 |
| `selfdrive/ui/tests/render_traffic_event_hud.cc` | 같은 그리기 코드를 NanoVG(EGL/GLES3)로 화면 밖에 그려 유형별 캡처 생성 |

## 한계
- **반대 차로·평행 도로:** 제외는 네이버가 경로 구간/링크에 붙인 결과를 따릅니다. 수집기가 별도로 기하 검증하지는 않습니다.
  - 근거: 붙은 위치가 자기 구간에서 100 m 넘게 떨어지면 제외합니다.
- **안심주행의 예측 도로:** 네이버가 예측한 도로가 실제로 갈 도로와 다르면, 그 도로의 항목이 보일 수 있습니다.
  - 차량이 예측 도로에서 50 m 넘게 벗어나면 목록을 무효로 합니다.
- **안심주행 항목의 갱신 시각:** 네이버 상세 정보로 보강되기 전에는 0입니다.
  - 그동안은 네이버 안내와 같이 표시하지 않습니다 (`unverified`).
