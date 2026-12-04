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

## 차량 로그로 확인하는 원작자 Kick 호환 조건

```sh
python -m openpilot.tools.ev6_kick_preflight 이전-rlog.zst 점등-rlog.zst 이후-rlog.zst
```

기록된 `CAMERA_SCC`, Hyundai CAN-FD Panda 설정, ECAN 수신 길이를 사용해 [원작자 `kick_compatible()`의 조건](https://github.com/ajouatom/openpilot/blob/66a728aee7393cac5cf8188ecb82279dfb8aa0ae/opendbc_repo/opendbc/car/hyundai/spas.py#L29-L37)을 비교합니다. SPAS1/2 CRC와 카운터를 따로 확인하고, 순정 레버의 CRC와 실제 카운터 변경 횟수를 보고합니다. 레버 카운터는 조작이 없을 때 반복될 수 있습니다.

APRK 진단 결과는 부팅 구간과 활성 안전 설정의 구간별 관측 건수입니다. 부팅 시 데이터 조회 응답은 진단 주소의 응답을 보여 줍니다. 점등 시험을 준비하려면 확장 세션 응답, 통신 인계 승인과 순정 SPAS 중단, 끝난 뒤의 복구 응답과 순정 수신 재개를 별도로 확인해야 합니다. 이 명령은 첨부된 로컬 로그만 읽습니다.

## 정차 진단 세션 오프라인 재생

```sh
python -m openpilot.tools.ev6_aprk_probe_replay all
```

빌드된 호스트 `libsafety.so`에서 EV6의 기록된 Panda 설정 `0x1d`를 사용합니다. 정상 응답, ECU 무응답, P단 이탈을 각각 모의 실행합니다. 출력의 `simulated_*` 값은 가상 ECU 결과이며, `native_tx_allowed`는 호스트 라이브러리에서 확인한 현재 송신 정책입니다.

실차 진단에서는 처음 요청을 내는 시점과 실제 전송 직전의 Park·정차를 Panda가 검사해야 합니다. 현재 H7 드라이버는 소프트웨어 큐에 넣기 전에 송신 권한을 검사합니다. 이후 TX FIFO에 들어간 개별 프레임의 취소 경로는 구현돼 있지 않습니다. 실제 전송 완료와 기본 세션 응답을 확인하고, 호스트 종료·기어 변경 때 복귀 의무를 Panda가 이어서 관리할 수 있는 송신 경로가 필요합니다. P단에서 정상 확장 및 복귀만 확인하는 이 단계에서는 통신 중단, 점등 명령, 주기적 진단 유지 요청을 사용하지 않습니다.

## H7 송신 슬롯 시험

```sh
bash panda/tests/test_aprk_queue_probe.sh
PANDA_H7_APRK_QUEUE_PROBE=1 scons -C panda --minimal board/obj/panda_h7_aprk_queue_probe.elf
```

호스트 시험은 슬롯 만료·취소와 송신 완료가 겹치는 경우를 모델링합니다. 정차 판정 모델은 두 기어 신호의 P, 네 바퀴 속도 0, 가속 페달 0, 원본 프레임의 CRC 판정과 연속 카운터를 검사합니다. 한번 무효가 된 정차 판정으로 승인했던 요청은 조건이 다시 맞아도 취소 상태를 유지합니다.

별도 H7 이미지는 차량에서 분리한 보드용 비서명 디버그 ELF입니다. 물리 CAN 트랜시버를 끄고 FDCAN 한 슬롯만 Queue로 설정합니다. 제한 동작 모드에서 예약 취소를 확인하고, 내부 루프백에서 실제 송신 완료 상태를 확인합니다. 두 검사가 성공하면 녹색, 실패하거나 결과를 확인하지 못하면 적색 LED를 유지한 뒤 멈춥니다. 기본 펌웨어에서는 기존 FIFO를 사용합니다. 이 시험으로 실제 차량 조건에서의 송신·복귀나 일반 송신과 섞일 때의 인터럽트 처리는 검증되지 않습니다. [Bosch M_CAN 기술 자료](https://www.bosch-semiconductors.com/media/ip_modules/pdf_2/m_can/mcan_users_manual_v331.pdf#page=71)

## 로그에서 1회 점멸 판독

```sh
python -m openpilot.tools.ev6_spas_check rlog.zst --observe-pulse left --start-at-ns 123456789000
```

`--start-at-ns`에는 양쪽 램프가 꺼져 있는 시험 시작 시점의 `logMonoTime`을 나노초 단위로 넣습니다. 좌우 방향은 각각 `left` 또는 `right`입니다. 550ms 이내에 해당 방향이 켜지고, 켜진 뒤 1초 이내에 꺼진 다음 1초간 어두운 상태가 이어지면 `single_lamp_pulse`로 분류합니다. 재점등, 운전자 입력, P단 이탈, 반대쪽이나 양쪽 점등, 피드백 누락과 조기 녹화 종료는 별도로 보고합니다. 판독 범위는 기록된 차량 램프 상태이며 물리 램프 동작과 명령 출처는 별도로 확인해야 합니다.

## ATC 최초 점등과 유지 요청

원작자의 Rust 브랜치 `f2b7af7b`에는 EV6 HDA2의 APRK가 진단 세션에는 응답하고 통신 중단은 거절한 기록이 있습니다. 당시 정차 시험에서도 램프가 켜지지 않았습니다. 이 사례에 대응한 Panda Piggyback 변경은 커밋의 검증 기록상 실차에서 실행되지 않았습니다. 별도 EV6 ATC 기록에는 램프 방향이 맞았다는 언급이 있으나, 최초 점등의 송신 주체와 설치 버전은 기록에 명시되지 않습니다. [Piggyback 변경](https://github.com/ajouatom/openpilot/commit/2e1c2ac0a29a3491939a334c27c5ef23575324a3) · [ATC 기록](https://github.com/ajouatom/openpilot/commit/4d6a4c9183e9524e0e04a90a1c5436ec76c8ccfc)

`AtcBlinkerSequencer`는 호출자가 승인한 ATC 요청을 받아 최초 점등 의도 `kick`을 한 번 반환합니다. 동일 요청의 송신 완료가 확인되고 같은 쪽 램프가 550ms 이내에 켜지면 유지 의도 `hold`를 반환합니다. 요청 종료, 운전자 레버 입력, 반대쪽 점등, 피드백 누락, 출력 경로 비가용 시 취소합니다. 취소된 요청 번호는 재사용할 수 없습니다. 호출자는 세션 안에서 증가하는 요청 번호, 단조 나노초 시각, 실제 송신 완료와 유효한 원시 램프·레버 피드백을 제공해야 합니다.

현재 모듈은 점등 의도만 계산하며 실제 ATC·Blinkhold 송신 경로에 연결돼 있지 않습니다. 차량 점검 메뉴는 P 상태에서 ATC 방향, 레버 및 램프 피드백을 표시합니다. 소프트웨어 요청 순서는 다음 테스트에서 재현합니다.

```sh
python -m pytest -q selfdrive/controls/tests/test_atc_blinker_request.py
```
