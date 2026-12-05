# Fire Rescue Robot

네오카 V2(Arduino Uno) 기반 자율주행 소방차. 단일 검은선 지도에서 블루투스 신고를 받아 신고된 집으로 이동하고, 화재를 확인하고 진압한 뒤 결과를 전송하고 복귀한다.

## 빠른 시작

```bash
# 1. 툴체인 준비 (최초 1회)
arduino-cli core install arduino:avr
arduino-cli lib install Servo

# 2. 컴파일
cd FireRescueRobot
arduino-cli compile --fqbn arduino:avr:uno .

# 3. 업로드 (HC-06 TXD를 D0에서 분리한 뒤)
arduino-cli upload --fqbn arduino:avr:uno -p /dev/cu.usbmodemXXXX .

# 4. 호스트 로직 테스트
cd ..
./test/host/run_tests.sh
```

마지막 측정 빌드 결과(부저 제거 전): Flash 16,220 B (50%), SRAM 1,429 B (69%). 부저 제거 후 수치는 재측정이 필요하다.

## 문서

| 문서 | 내용 |
|---|---|
| [docs/pinout.md](docs/pinout.md) | 핀 연결표, 전원, HC-06 분배, 하드웨어 충돌 확인 |
| [docs/protocol.md](docs/protocol.md) | 블루투스 명령/응답 프로토콜 |
| [docs/map.md](docs/map.md) | 지도 구조, 집 번호 판별 방식, 지도 교체 방법 |
| [docs/calibration.md](docs/calibration.md) | 센서, 서보, 타이밍 보정 절차 |
| [docs/test-scenarios.md](docs/test-scenarios.md) | 단위/벤치/실물/안전 테스트 |
| [docs/build.md](docs/build.md) | 빌드, 업로드, 문제 해결 |

## 핵심 설계 결정

### 1. 집 번호를 어떻게 아는가

**교차로 횟수로 세지 않는다.** 경로 계획과 막다른 길로 목적지에 도달한다.

1. **경로 계획(BFS)**: 지도 그래프에서 교차로별 이동 방향을 미리 계산한다.
2. **막다른 길**: 모든 목적지는 출구가 하나인 진입로 끝이다.
3. **도착 판정**: 진입로 끝에서 라인이 끊기거나, 진입로를 가로지르는 검은 정지선을 만나면 도착으로 처리한다.

모든 목적지의 도착 코드는 0이다. 집 번호를 물리적으로 검증하지는 않는다. 경로를 잘못 따라가도 라인 끝이면 도착으로 처리된다.

### 2. 안전 우선순위

`loop()` 최상단에서 **물 부족 + 펌프 작동 중이면 즉시 펌프 OFF**를 다른 어떤 처리보다 먼저 수행한다. 진압 중에는 모터를 정지시킨다.

### 3. 논블로킹

`delay()`는 `setup()`과 보정 스케치에만 있다. 모든 대기는 `millis()` 타임아웃이며, 상태 머신은 한 번에 하나의 상태만 실행한다.

## 소스 구조

```
FireRescueRobot/
|-- FireRescueRobot.ino          초기화 + loop() 조립만
`-- src/
    |-- config/
    |   |-- PinConfig.h          핀 번호 (유일한 출처)
    |   |-- RobotConfig.h        속도/게인/임계값/타임아웃
    |   `-- MapConfig.h/.cpp     노드/간선 테이블 (지도 교체 지점)
    |-- sensors/
    |   |-- LineSensor.*         TCRT5000 5채널, 마스크/위치
    |   |-- FlameSensor.*        KY-026 1개(D8), 확정/debounce
    |   `-- WaterLevelSensor.*   A5 ADC, 히스테리시스
    |-- control/
    |   |-- MotorController.*    연속회전 서보 2개
    |   `-- PumpController.*     릴레이, 최대 작동시간
    |-- navigation/
    |   |-- MapManager.*         그래프 질의 + 부팅 검증
    |   |-- PathPlanner.*        BFS, 회전 판정, 역순 복귀
    |   |-- LineFollower.*       PD 라인 추적
    |   |-- JunctionController.* 넓은 검은 띠 감지
    |   |-- ArrivalDetector.*    띠 개수 세기, 라인 종료
    |   `-- RouteDriver.*        경로 실행 (주행+교차로+도착)
    |-- communication/
    |   |-- CommandParser.*      줄 프로토콜 파싱 (호스트 테스트 대상)
    |   `-- BluetoothManager.*   Serial 버퍼링/송신/큐
    `-- system/
        |-- StateManager.*       상태/진입시각/STATUS 송신
        `-- RescueController.*   미션 전체 조정
```

### 의존성

`.ino`가 객체를 소유하고 `RescueController::Deps`로 묶어 전달한다. 모듈은 전역 상태를 갖지 않는다.

```
.ino
 `- RescueController
     |- StateManager ----------> BluetoothManager
     |- MapManager, PathPlanner        (Arduino 비의존)
     |- RouteDriver
     |   |- LineFollower --> LineSensor, MotorController
     |   |- JunctionController --> LineSensor, MotorController
     |   `- ArrivalDetector           (Arduino 비의존)
     |- PumpController
     |- FlameSensor / WaterLevelSensor
     `- BluetoothManager --> CommandParser (Arduino 비의존)
```

`MapConfig`, `MapManager`, `PathPlanner`, `BandDetector`, `ArrivalDetector`, `CommandParser`는 Arduino API를 쓰지 않으므로 `test/host`에서 그대로 검증한다.

나머지 모듈은 `test/host/shim`의 최소 Arduino shim 위에서 **실제 소스를 그대로 컴파일**해 전체 미션을 시뮬레이션한다(11 시나리오). 핀 계층만 가짜이므로 상태 머신, 안전 로직, 펌프 제어가 실제 코드 그대로 검증된다.

### 모듈 책임

| 모듈 | 책임 | 의존 |
|---|---|---|
| `PinConfig` | 모든 핀 번호 | 없음 |
| `RobotConfig` | 모든 보정값/타임아웃 | 없음 |
| `MapConfig` | 노드/간선/도착코드 테이블 | 없음 |
| `MapManager` | 그래프 질의, 부팅 검증(연결성/leaf/중복) | MapConfig |
| `PathPlanner` | BFS 최단 경로, 회전 계산, 역순 복귀 | MapConfig, MapManager |
| `LineSensor` | 5채널 읽기, 마스크, 가중 위치 | PinConfig, RobotConfig |
| `LineFollower` | PD 제어로 라인 유지 | LineSensor, MotorController |
| `JunctionController` | 넓은 띠 확정 + 쿨다운/재감지 방지 | LineSensor |
| `ArrivalDetector` | 띠 개수, 라인 종료, 도착 코드 대조 | RobotConfig |
| `RouteDriver` | 경로 1개 실행, 회전/재포착/도착 | 위 3개 + MotorController |
| `MotorController` | 속도에서 펄스폭(us) 변환, 정지/일시정지/비상정지 | PinConfig, RobotConfig |
| `PumpController` | 릴레이 극성, 최대 작동시간 | PinConfig, RobotConfig |
| `FlameSensor` | 단일 채널 확정/debounce | PinConfig, RobotConfig |
| `WaterLevelSensor` | ADC, 히스테리시스 | PinConfig, RobotConfig |
| `CommandParser` | 줄 프로토콜 파싱/검증 | MapConfig, RobotConfig |
| `BluetoothManager` | 수신 버퍼/큐, 메시지 송신 | CommandParser |
| `StateManager` | 상태 저장/전이/STATUS 송신 | BluetoothManager |
| `RescueController` | 미션 조정, 안전 최우선 | 전체 |

## 테스트

### 자동 테스트 (호스트)

```bash
./test/host/run_tests.sh
```

| 스위트 | 대상 | 체크 수 |
|---|---|---|
| `test_map_and_path` | 지도 검증, BFS, 회전 판정, 역순 복귀 | 437 |
| `test_band_detector` | 교차로 중복 카운트 방지 4중 가드 | 101 |
| `test_sensors` | **LineSensor, FlameSensor, WaterLevelSensor** | 60 |
| `test_actuators` | **MotorController, PumpController** (펄스 매핑, 릴레이 극성, 안전) | 51 |
| `test_arrival_and_protocol` | 도착 코드, 줄 프로토콜 | 93 |
| `test_mission_sim` | 전체 미션 11 시나리오 (실제 펌웨어 + Arduino shim) | 145 |

합계 **887 checks, 0 failure**.

### 실물 테스트 (Arduino)

| 스케치 | 대상 | 판정 |
|---|---|---|
| `tests/01_line_array` | HW-871 5채널, 채널 순서, 극성 | PASS/INCOMPLETE |
| `tests/02_flame` | KY-026 단일(D8), 극성/확정/해제, 오탐 | PASS/INCOMPLETE |
| `tests/03_water` | 수위 ADC 범위, 히스테리시스 채터링 | PASS/INCOMPLETE |
| `tests/05_motors` | 방향, 정지(`s`), 정지 펄스, 직진 드리프트, 트림 탐색 | 수동 관찰 |
| `tests/06_pump` | 부팅 안전, 릴레이 극성, 최대 작동 시간 | PASS/FAIL |
| `tests/07_timing` | 교차로/띠/간격 시간 측정 | OK/TOO SHORT |
| `tests/08_bluetooth` | HC-06 링크, 종료 문자, 프로토콜 문자열 | 수동 관찰 |

### 나머지

| 계층 | 명령/문서 | 결과 |
|---|---|---|
| 펌웨어 | `arduino-cli compile --fqbn arduino:avr:uno .` | Flash 50%, SRAM 69% |
| 벤치 리허설 | `docs/test-scenarios.md` B1~B5 (`BENCH:1` + `SIM:*`) | 수동 |
| 실물 통합 | `docs/test-scenarios.md` C1~C8 | 수동 |
| 안전 | `docs/test-scenarios.md` D1~D7 | 수동 |

## 지도 교체

`src/config/MapConfig.cpp`의 `EDGES[]`와 `NODE_BARS[]`만 수정한다.

현재 지도는 중앙 세로 축(`C_CENTER - B_CENTER - A_CENTER`)에 A, B 가로 도로가 붙은 트리 구조임.
A열에 `HOUSE_1~3`(위), `HOUSE_4~5`(아래), B열에 `HOUSE_6~7`(위), `HOUSE_8~9`(아래)가 각각 막다른 길로 붙어 있음(`H4`/`H6`, `H5`/`H7`은 서로 미연결). 맨 아래 중앙 교차로 왼쪽이 급수소, 오른쪽이 소방서임. HOME에서 서쪽으로 출발해 첫 교차로(`JUNCTION_C_CENTER`)에서 오른쪽(북쪽)으로 꺾어 올라감.

```cpp
const MapEdge EDGES[] MAP_PROGMEM = {
    {FIRE_STATION, JUNCTION_C_CENTER, Dir::WEST},
    {WATER_STATION, JUNCTION_C_CENTER, Dir::EAST},
    ...
};
```

규칙:
- 목적지는 출구 1개(막다른 길)
- 간선은 한 번만 등록 (양방향 자동)
- 같은 노드에서 같은 방향 중복 금지
- 도착 코드 0은 중복 허용, 0이 아닌 코드는 중복 금지

위반 시 부팅에서 `ERROR:MAP_INVALID`를 보내고 출동을 거부한다. 자세한 내용은 [docs/map.md](docs/map.md).

## 알려진 제약

| 항목 | 내용 |
|---|---|
| D8 | 네오카 V2의 IR LED 위치. KY-026 사용 시 해당 부품 제거 필요 (D9는 미사용) |
| D0/D1 | USB와 공유. 업로드 시 HC-06 TXD 분리, 시리얼 모니터 사용 불가 |
| 교차로 물리 ID | 5채널 디지털 센서로는 불가능. 경로 추적 + 라인 끝으로 대체 |
| 급수 완료 | 급수소가 3초 채우고, 로봇은 수위 회복 후 3초 대기해 출발함. 수동은 `REFILL:DONE` |
| 회전 정확도 | 시간 기반(`TURN_90_MS`). 자이로 없음, 실측 보정 필수 |
