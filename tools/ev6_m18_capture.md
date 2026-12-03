# EV6 M18-S SPAS 발신 방향 검증

순정 배선이 연결된 상태에서 M18-S 분기의 송신 방향을 독립적으로 관측한 계측 결과를 사용합니다. 두 방향은 같은 단조 시계로 기록하고, CAN 중재가 끝난 뒤 ACK가 시작되기 전 구간에서 판정합니다. 일반 rlog의 버스 번호, 동일 프레임의 시각 차이, Panda `returned` 기록은 기존 트래픽을 비교할 때 참고합니다.

계측 결과를 아래 JSONL 형식으로 정리한 뒤 저장소 환경에서 확인합니다.

```sh
python -m openpilot.tools.ev6_m18_capture capture.jsonl
```

## 입력 파일

JSONL은 한 줄에 객체 하나를 담습니다. 첫 줄에 헤더, 가운데에 프레임, 마지막 줄에 종료 기록을 둡니다. 아래에 명시된 키만 사용합니다.

| 줄 | 필드 | 값 |
| --- | --- | --- |
| 헤더 | `type`, `format`, `capture_point` | `"capture"`, `"ev6-m18-source-v1"`, `"M18-S"` |
| 헤더 | `method`, `clock`, `phase` | `"passive_directional"`, `"shared_monotonic"`, `"post_arbitration_pre_ack"` |
| 헤더 | `intact_wiring`, `orientation_verified`, `calibration_verified` | 각각 JSON 불리언 `true`. 배선 유지, 계측 방향 확인, 보정 확인을 실제로 마친 경우에만 기록합니다. |
| 프레임 | `type` | `"frame"` |
| 프레임 | `time_ns` | 양의 정수. 두 CAN ID를 합친 프레임 전체에서 엄격히 증가해야 합니다. |
| 프레임 | `can_id`, `data_hex` | 십진 정수 `357`은 SPAS1 24바이트, `362`는 SPAS2 32바이트입니다. 데이터는 공백 없는 16진 문자열입니다. |
| 프레임 | `direction`, `margin_ps` | 방향은 `"from_module"`, `"toward_module"`, `"unknown"` 중 하나입니다. 여유는 보정된 피코초 단위의 0 이상 정수입니다. |
| 종료 | `type`, `frame_count`, `dropped_frames` | `"end"`, 실제 프레임 줄 수, 계측에서 보고한 누락 프레임 수. 두 수치는 0 이상 정수입니다. |

`margin_ps`는 방향을 판별할 때 계측 보정과 불확도를 반영한 여유입니다. 양의 여유가 있을 때 방향을 인정합니다. 여유가 없거나 방향을 판별할 수 없으면 `unknown`으로 기록합니다.

## 결과 해석

도구는 두 CAN ID 각각 최소 10개, 유효한 CRC, 255에서 0으로 되돌아가는 연속 카운터, ID별 최대 100ms 간격을 확인합니다. `frame_count`는 실제 줄 수와 일치해야 하고 `dropped_frames`는 0이어야 합니다. 모든 방향이 `from_module`이어야 하고, 중립에서 좌측 또는 우측 요청으로 바뀐 SPAS2 앞뒤 100ms 이내에 각각 SPAS1이 있어야 합니다. 모두 충족하면 `supports_module_direction`을 반환합니다. 정차 전부터 점멸 요청이 이어진 구간만 있다면 시작 시점의 방향은 `inconclusive`로 남습니다.

도구는 서명 없는 JSONL에 기록된 계측값과 작업자의 확인 표시가 일관되는지 검사합니다. 실제 배선, 방향 확인, 보정의 신뢰성은 계측 원본과 작업 기록으로 확인합니다. 분석용 JSONL은 두 SPAS ID와 명시된 필드로 제한해 VIN, 위치, 경로 ID 등 개인정보를 보호합니다.

다음 실차 시험을 판단하려면 `supports_module_direction` 결과와 계측 원본, 같은 구간의 차량 로그를 함께 확인합니다. 방향 판정만으로 순정 송신과 충돌하지 않는 점등 경로를 판단할 수 없습니다.

기어, 레버, 램프 상태는 기존 차량 로그로 확인합니다. 기존 차량 로그에서 확인한 P 진입 후 점멸 유지와 P 상태에서 새로 요청해 점등하는 동작은 별개의 검증 항목입니다. 이 도구는 계측 파일을 오프라인에서 읽습니다.
