# 네이티브 온로드 화면

주행 화면만 Rust로 다시 그립니다. 홈, 설정, 사이드바에서 여는 화면은 기존 UI(raylib)가 그대로 맡습니다. 설정 `CarrotUiRenderer`의 기본값은 `0`(기존 화면)이고, `1`이면 이 화면을 씁니다. `0`일 때는 이 폴더의 라이브러리를 읽지 않습니다.

carrot-wip의 모던 화면을 ms-xy1.0의 C3X 화면에 맞춰 옮긴 것입니다. carrot-wip에서는 C4를 주차한 상태로 확인했고, C3X 실기 검증은 아직 하지 않았습니다. 처음에는 **주차한 채로** 화면, 경고, 터치를 먼저 봅니다.

## ms-xy1.0에서 다른 점
- 속도 상자, 안내 아이콘, 정체 막대, 신호, 자동 추월 표시는 기존 화면의 자리와 뜻을 그대로 씁니다. 무엇을 보여줄지는 기존 HUD 코드가 정하고, `selfdrive/ui/native_hud.py`가 20 Hz로 JSON 한 줄에 담아 `carrot_onroad_hud`로 넘깁니다. 그림은 `components/src/msxy`와 `components/src/screen/msxy.rs`에 있습니다.
- JSON을 받지 못하면(Carrot Web의 당근 비전, C4) carrot-wip의 배치로 그립니다.
- 후측방 차량(BSD)은 늘 빨간색입니다. 주행 경로와 차선은 앞차까지만 그립니다.
- 운전자 모니터링, 충격 안내, 날짜·시계, 차로 모드 글자는 그리지 않습니다.

## 켜고 끄기
**주차 중에** `/data/openpilot`에서 실행합니다.

```bash
# 켜기 (다시 끄려면 1 대신 0)
python3 -c "from openpilot.common.params import Params; Params().put_int('CarrotUiRenderer', 1)"

# 적용. UI가 잠깐 꺼졌다가 다시 뜸
pkill -f selfdrive.ui.ui
```

`prebuilt/aarch64`의 완성 파일을 씁니다. 지금 코드로 만든 파일이 아니면 읽지 않고 기존 화면으로 갑니다. `crates`, `assets`, 메시지 정의, `msgq` 가운데 하나라도 고치면 지정된 Rust 도구가 있는 환경에서 다시 만들어 넣습니다. 빠뜨리면 `tools/tests/test_prebuilt.py`가 알립니다.

```bash
cd openpilot/selfdrive/ui/onroad_native
CARROT_ONROAD_PC=0 cargo build --release --locked --offline -p app --target aarch64-unknown-linux-gnu
cp target/aarch64-unknown-linux-gnu/release/libcarrot_onroad.so prebuilt/aarch64/
python3 tools/input_hash.py write prebuilt/aarch64 --arch aarch64
```

켰는데 기존 화면이 나오면 로그의 `onroad renderer` 줄에 까닭이 있습니다. 한 번 실패하면 그 부팅 동안, 세 부팅을 이어서 실패하면 계속 기존 화면을 씁니다. 그리기 시작하고 5분 안에 기기가 통째로 꺼지면 다음 부팅은 기존 화면으로, 두 번 이어지면 계속 기존 화면으로 갑니다. 켜기 명령을 다시 실행하면 처음부터 시도합니다.

| 환경 변수 | 뜻 |
|---|---|
| `CARROT_UI_RENDERER=legacy\|native` | 설정보다 먼저 봄 |
| `CARROT_UI_FOLLOW=camera\|model` | 한 장을 그릴 때. `model`(기본값)은 주행 모델이 끝나면 모델이 본 장면에 그림, `camera`는 카메라 장면이 오면 바로 그리고 선을 차가 움직인 만큼 옮김. 화면이 빨라지지만 GPU 를 먼저 써서 주행 모델이 조금 늦어짐 |

## 한 프레임
```text
메시지·카메라·파일 → UiSnapshot → 배치 → Scene → GPU → 화면
     ingest            model     components  scene  raster  platform
```

| crate | 하는 일 |
|---|---|
| `platform` | DRM, EGL, 터치, 패널 색 보정 |
| `ingest` | msgq·VisionIPC 받기, 해석, 오래된 값 거르기 |
| `model` | 화면에 필요한 값만 모은 `UiSnapshot` |
| `components` | 화면 요소. 요소마다 파일 하나, `resolve`(무엇을)와 `draw`(어떻게) |
| `scene` | 그림 목록, 글자 배치, 도로 투영 |
| `raster` | `scene`을 GLES 3으로 그림. 브라우저에서는 WebGL2. CPU 판은 비교와 예비용 |
| `webgl` | 브라우저의 WebGL2를 `glow`와 같은 모양으로 부름. 다른 곳에서는 비어 있음 |
| `recorder` | 녹화 프로세스. 화면에서 받은 그림을 하드웨어로 압축해 mp4로 적음 |
| `app` | 그리는 스레드와 C API(`include/carrot_onroad.h`) |
| `replay` | 주행 기록을 그림으로 만드는 PC 도구 |

카메라 장면이 오면 바로 그립니다. 주행 모델은 그 장면을 약 35ms 뒤에 읽어 내므로, 이때 가진 선은 앞 장면에서 본 것입니다. `ingest`가 두 장면 사이에 차가 움직인 만큼 선을 옮기고, `platform`이 장면마다 화면에 머무는 시간을 50ms로 맞춥니다(일찍 온 그림을 길어도 17ms 붙듦).

아래 crate는 위 crate를 모릅니다. `unsafe`는 `platform`, `ingest`, `raster`, `webgl`, `recorder`, `app`에만 둡니다. 둘 다 시험이 검사합니다.

그릴 면이 기기 화면(2160×1080, 536×240)과 크기가 다르면 `Scene::enlarge`와 `Stage::enlarged`에 배율을 줍니다. 다 그린 그림을 늘이지 않고 그 크기로 다시 담고 구워 또렷합니다. Carrot Web의 [당근 비전](../../carrot/vision/README.md)이 이렇게 씁니다.

기존 UI와 만나는 곳은 `selfdrive/ui/`의 `renderer_select.py`(고르기), `native_host.py`(넘기고 받기), `native_hud.py`(운전 정보), `native_display.py`(화면 되돌리기)입니다.

## 화면 녹화
```text
화면에 나간 그림 → GPU가 줄여서 NV12로 → 다음 장면 때 공유 메모리로 → 녹화 프로세스 → 압축 칩 → 1분짜리 mp4
```

오른쪽 아래 차 그림과 Carrot Web의 `Record`가 녹화를 켜고 끕니다. 네이티브가 그리는 동안에만 `native_recorder.py`가 기존 녹화를 대신합니다. 파일은 `/data/media/0/videos`에 C3 1440×720, C4 1072×480으로 생깁니다. 그리는 스레드는 GPU도 녹화도 기다리지 않고, 늦으면 영상에서 그 장만 빠집니다. 장마다 화면에 나간 시각을 적어 배속은 늘 1배입니다. 녹화 프로세스는 녹화할 때만 뜨고 작은 코어에서 가장 낮은 우선순위로 돕니다. 실패해도 녹화만 꺼집니다.

켜고 첫 장을 적기까지 1~2초쯤 걸립니다. 그동안 차 그림 위의 `REC`는 회색이고, 적기 시작하면 빨갛습니다. 녹화하지 못하면 같은 자리에 까닭(`저장공간 부족`, `녹화 실패`)을 5초 동안 보여줍니다.

기기에서 아직 확인하지 않았습니다. 기기용 파일을 qemu와 흉내 낸 압축 칩으로만 돌려 보았습니다. 남은 공간이 2GB보다 적으면 녹화하지 않습니다. 까닭은 로그의 `screen recorder` 줄에 있습니다.

## 고치고 시험하기
리눅스(WSL 포함)에서 `capnproto`, `clang`, `ffmpeg`, Mesa EGL·GLES가 필요합니다.

```bash
cargo fmt --all && cargo clippy --workspace --all-targets -- -D warnings && cargo test --workspace

# 주행 기록(rlog.zst + video.mp4)을 5초마다 그림으로. GPU와 CPU 결과도 견줌
cargo run --release -p replay -- run <기록 폴더> --out <폴더> --compare
```

| 바꾼 것 | 다시 할 일 |
|---|---|
| [디자인 시스템](https://github.com/jominki354/CarrotPilot_hmi_design_system) 토큰 | `tools/tokens.py import <폴더>` 뒤 `generate` |
| `Cargo.lock` | `tools/vendor.py` |
| `crates`, `assets`, `Cargo.*`, 메시지 정의, `msgq` | `prebuilt/aarch64`를 다시 만들기(위) |

`tokens.rs`와 `vendor/`는 직접 고치지 않습니다. 주행 영상, 위치, 차량 정보는 저장소에 넣지 않습니다.
