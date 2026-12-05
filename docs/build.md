# 빌드 및 업로드

## 1. 요구 사항

| 항목 | 버전 | 비고 |
|---|---|---|
| Arduino IDE | 2.x 권장 | 또는 `arduino-cli` 1.6+ |
| 코어 | `arduino:avr` 1.8.8 | Uno |
| 라이브러리 | `Servo` 1.3.0 | 코어에 포함된 버전 사용 |

## 2. arduino-cli로 빌드

```bash
# 최초 1회
arduino-cli core install arduino:avr
arduino-cli lib install Servo

# 컴파일
cd FireRescueRobot
arduino-cli compile --fqbn arduino:avr:uno .

# 업로드 (포트 확인)
arduino-cli board list
arduino-cli upload --fqbn arduino:avr:uno -p /dev/cu.usbmodem14101 .
```

이 저장소의 검증 결과 (2026-11-14, macOS):

```
스케치는 프로그램 저장 공간 16096 바이트(49%)를 사용. 최대 32256 바이트.
전역 변수는 동적 메모리 1424바이트(69%)를 사용, 624바이트의 지역변수가 남음. 최대는 2048 바이트.
```

## 3. Arduino IDE로 빌드

1. `FireRescueRobot/FireRescueRobot.ino`를 연다. **폴더째 열어야** `src/`가 함께 열린다.
2. 보드: Arduino Uno, 포트: 해당 USB 포트.
3. 업로드.

> `src/` 하위 폴더의 `.cpp`는 Arduino 빌더가 컴파일하지 않는다. 따라서 모든 구현 파일이 `src/` **바로 아래 하위 폴더**에 있고, `.ino`가 `"src/..."` 형태로 include한다. 이 구조를 유지해야 한다.

## 4. 업로드 시 HC-06 처리

D0/D1은 USB 시리얼과 공유된다.

- **업로드 전:** HC-06의 TXD를 D0에서 분리한다.
- **업로드 후:** 다시 연결하고 전원을 재투입한다.
- **시리얼 모니터:** BT 연결 중에는 사용할 수 없다. 로그는 블루투스로 `DBG:` 접두사와 함께 받는다.

## 5. 센서/액추에이터 테스트 스케치

각 스케치는 PASS/FAIL 또는 OK/TOO SHORT 로 자체 판정한다. 배선과 판정 요약은 `tests/README.md`에 있다.

| 폴더 | 대상 |
|---|---|
| `tests/01_line_array` | 라인 센서 5채널, 채널 순서, 극성 |
| `tests/02_flame` | 불꽃 센서 단일(D8), 극성/확정/해제, 오탐 |
| `tests/03_water` | 수위 센서 범위, 히스테리시스 |
| `tests/05_motors` | 모터 방향, 정지(`s`), 정지 펄스, 트림 탐색 |
| `tests/06_pump` | 펌프/릴레이 안전, 최대 작동 시간 |
| `tests/07_timing` | 교차로/도착 띠 시간 측정 |
| `tests/08_bluetooth` | HC-06 링크 |

```bash
cd tests/01_line_array
arduino-cli compile --fqbn arduino:avr:uno .
arduino-cli upload --fqbn arduino:avr:uno -p /dev/cu.usbmodem14101 .
```

각 `tests/*` 폴더에는 `FireRescueRobot/src`로 향하는 `src` 심볼릭 링크가 있다. 링크가 없는 환경에서 복사했다면 다음으로 복구한다.

```bash
for d in tests/*/; do ln -sfn ../../FireRescueRobot/src "$d/src"; done
```

## 6. 호스트 테스트

Arduino 툴체인 없이 검증한다. 센서, 액추에이터 모듈은 `test/host/shim`의 최소 Arduino shim 위에서 **실제 소스 그대로** 컴파일된다.

```bash
./test/host/run_tests.sh
```

```
[host] test_map_and_path          437 checks, 0 failure(s)
[host] test_band_detector         101 checks, 0 failure(s)
[host] test_mission_sim           145 checks, 0 failure(s)
[host] test_sensors                60 checks, 0 failure(s)
[host] test_actuators              51 checks, 0 failure(s)
[host] test_arrival_and_protocol   93 checks, 0 failure(s)
```

합계 887 checks.

| 스위트 | 검증 대상 |
|---|---|
| `test_sensors` | 라인 극성/마스크/가중 위치, 불꽃 debounce와 확정 지연, 수위 히스테리시스 |
| `test_actuators` | 속도에서 펄스 매핑, 클램핑, invert, 비상정지 래치, 일시정지/재개, 릴레이 극성, 부팅 시 펌프 OFF, 최대 작동 시간 |

## 7. 메모리

| 항목 | 값 | 한도 |
|---|---|---|
| Flash | 16,220 B (50%) | 32,256 B |
| SRAM (전역) | 1,429 B (69%) | 2,048 B |
| SRAM 여유 | 619 B | - |

현재 SRAM은 69%로 목표(70% 이하) 안에 있다. 추가 기능으로 70%를 넘으면 `MAX_ROUTE_NODES`(8)와 `BT_RX_BUFFER_SIZE`(32)를 먼저 줄인다.

## 8. 문제 해결

| 증상 | 원인 | 조치 |
|---|---|---|
| `Servo.h: No such file` | 라이브러리 미설치 | `arduino-cli lib install Servo` |
| `undefined reference` | `src/` 밖의 `.cpp` | 파일을 `src/` 하위로 이동 |
| 업로드 실패 (포트 없음) | HC-06이 D0를 점유 | TXD 분리 |
| 부팅 시 펌프 작동 | 릴레이 극성 반대 | `RELAY_ACTIVE_LOW` 반전 |
| 서보가 한쪽만 돎 | 3접점 스위치/전원 | `docs/pinout.md` H3, H4 |
| `ERROR:MAP_INVALID` | 지도 테이블 규칙 위반 | `docs/map.md` 규칙 |
