# 테스트 시나리오

## A0. 센서, 액추에이터 호스트 테스트 (자동, 하드웨어 불필요)

```bash
./test/host/run_tests.sh
```

| 스위트 | 대상 | 체크 |
|---|---|---|
| `test_sensors` | LineSensor, FlameSensor, WaterLevelSensor | 60 |
| `test_actuators` | MotorController, PumpController | 51 |

핵심 검증 항목:

| 항목 | 의미 |
|---|---|
| 라인 위치 가중 평균 | 좌 -200 / 중앙 0 / 우 +200, 다채널 평균 |
| 시뮬레이션 오버라이드 | 핀 값보다 주입값이 우선, `SIM_NONE`으로 해제 |
| 불꽃 확정 지연 | `FLAME_CONFIRM_MS` 이전에는 `present`가 켜지지 않음 |
| 불꽃 짧은 깜빡임 | 라이터 flicker를 화재로 오판하지 않음 |
| 수위 히스테리시스 | 임계값 근처에서 펌프 채터링 없음 |
| 모터 펄스 매핑 | `SERVO_STOP_US +/- span`, 클램핑, invert |
| 비상정지 래치 | `emergencyStop()` 후 명령 무시, `clearInhibit()`로 해제 |
| 펌프 부팅 안전 | 전원 투입 시 릴레이 OFF |
| 릴레이 극성 | `RELAY_ACTIVE_LOW` 반영 |
| 펌프 최대 작동 | `PUMP_MAX_ON_MS` 초과 감지 |
| `off()` 재확인 | 이미 꺼져 있어도 안전 레벨을 다시 씀 |

## A. 실물 센서 테스트 (순서대로, 각 스케치가 자체 판정)

각 단계는 **PASS를 받은 뒤에만** 다음으로 넘어간다.

| 단계 | 스케치 | 판정 기준 |
|---|---|---|
| A1 | `tests/01_line_array` | HW-871 5채널 모두 B/W 관측 -> `RESULT: PASS` |
| A2 | `tests/05_motors` | `f` 전진, `s` 완전 정지, `l`/`r` 제자리 회전 |
| A3 | `tests/05_motors` + 실제 라인 | 1m 직진 드리프트 10cm 이내, `p`로 정지 펄스 확정 |
| A4 | `tests/07_timing` | 교차로/띠 시간이 임계값보다 김, 간격이 `ARRIVAL_END_MS`보다 짧음 |
| A5 | `tests/02_flame` | `RESULT: PASS` (감지/해제 + 오탐 없음) |
| A6 | `tests/03_water` | `RESULT: PASS` (span > 150, 채터링 없음) |
| A7 | `tests/06_pump` | 부팅 시 펌프 OFF, 최대 작동 시간 통과 |
| A8 | `tests/08_bluetooth` | 20회 왕복 손실 0, 종료 문자 확인 |

## B. 벤치 리허설 (지도 없이, `SIM:*` + `BENCH:1`)

바퀴를 공중에 띄운다. `BENCH:1`은 라인 추적과 라인 이탈 판정을 끄고, 경로 진행을 `SIM:JUNCTION` / `SIM:END`로만 결정하게 한다. **지도 순서가 틀리면 여기서 바로 드러난다.**

### 공통 준비

```
BENCH:1
HOME
```

### B1. 정상 진압 (집 3)

```
SIM:FLAME:3
FIRE:HOUSE_3           <- ACK:HOUSE_3, STATUS:DISPATCH
SIM:JUNCTION 4회        <- 목적지 진입로까지
SIM:END                <- STATUS:FIRE_CHECK
                        -> (화재 감지) STATUS:SUPPRESS
SIM:FLAME:0             <- RESULT:SUCCESS, STATUS:RETURN
SIM:JUNCTION 4회         <- 복귀 경유
SIM:END                 <- STATUS:IDLE
```

집3 경로: `FIRE_STATION -> JUNCTION_C_CENTER -> JUNCTION_B_CENTER -> JUNCTION_A_CENTER -> JUNCTION_A_RIGHT -> HOUSE_3` = 교차로 4개.

복귀 경로: `HOUSE_3 -> JUNCTION_A_RIGHT -> JUNCTION_A_CENTER -> JUNCTION_B_CENTER -> JUNCTION_C_CENTER -> FIRE_STATION` = 교차로 4개.

### B2. 오신고 (집 1)

```
FIRE:HOUSE_1
SIM:JUNCTION 4회
SIM:END                <- STATUS:FIRE_CHECK (불꽃 없음)
                        -> 6초 후 RESULT:FALSE_ALARM
SIM:JUNCTION 4회
SIM:END                <- STATUS:IDLE
```

### B3. 물 부족 -> 급수 -> 재진압

```
SIM:FLAME:3
FIRE:HOUSE_3
SIM:JUNCTION 4회
SIM:END                <- STATUS:SUPPRESS
SIM:WATER:1            <- STATUS:WATER_REFILL (펌프 즉시 OFF)
SIM:JUNCTION 4회        <- 급수소 진입로까지
SIM:END                <- STATUS:WATER_REFILL 유지 (급수 대기)
SIM:WATER:0            <- 수위 회복 -> REFILL=FULL
(3초 대기)              <- 자동 DONE, STATUS:RETURN_TO_FIRE
SIM:JUNCTION 4회        <- HOUSE_3 복귀
SIM:END                <- STATUS:SUPPRESS (재진압)
SIM:FLAME:0            <- RESULT:SUCCESS
```

> `SIM:WATER:0`은 실제 센서 값으로 돌아간다. 실제 탱크가 비어 있으면 `SIM:WATER:0` 대신 `REFILL:DONE`을 보낸다. 둘을 연속으로 보내면 자동 DONE과 충돌해 `BAD_COMMAND`가 될 수 있다.

### B4. 오신고 후 복귀 중 긴급 정지

```
FIRE:HOUSE_2
SIM:JUNCTION 3회
SIM:END                <- STATUS:FIRE_CHECK
(6초 대기)              <- RESULT:FALSE_ALARM
STOP                   <- ERROR:STOPPED (RESULT 이후에도 동작)
FIRE:HOUSE_1           <- ERROR:BUSY
RESET                  <- STATUS:IDLE
HOME
```

복귀 경로는 `HOUSE_2 -> JUNCTION_A_CENTER -> JUNCTION_B_CENTER -> JUNCTION_C_CENTER -> FIRE_STATION`이므로 `SIM:JUNCTION` 3회가 필요하다.

### B5. 잘못된 입력

| 전송 | 기대 |
|---|---|
| `FIRE:HOUSE_9` | `ERROR:BAD_COMMAND` |
| `FIRE:JUNCTION_A` | `ERROR:BAD_COMMAND` |
| `FIRE:HOUSE_1` (HOME 전) | `ERROR:POSITION_UNKNOWN` |
| `REFILL:DONE` (급수 중 아님) | `ERROR:BAD_COMMAND` |
| 40바이트 쓰레기 | `ERROR:BAD_COMMAND` |

## C. 실물 통합 (지도 위)

```
BENCH:0
HOME
```

| # | 시나리오 | 합격 기준 |
|---|---|---|
| C1 | 직선 왕복 | 라인 이탈 0회 |
| C2 | 교차로 직진 | 정지 후 재출발, 라인 유지 |
| C3 | 교차로 좌/우회전 | 회전 후 30cm 내 라인 재포착 |
| C4 | 막다른 길 180도 | 회전 후 복귀 방향 정확 |
| C5 | 집1~4 도착 | 진입로 끝/정지선에서 도착, 5회 반복 |
| C6 | 급수지역 도착 | 진입로 끝/정지선에서 도착 |
| C7 | 소방서 복귀 | 도착 후 180도 파킹, `STATUS:IDLE` |
| C8 | 신고->진압->복귀 전체 | 10회 중 8회 이상 성공 |

### C5~C7 실패 시 진단

| 증상 | 원인 | 조치 |
|---|---|---|
| 도착하지 못함 | 정지선/라인 끝 감지 실패 | `ARRIVAL_ARM_MS`, `ARRIVAL_STOP_BAR_MS`, `ARRIVAL_END_MS` 확인 |
| 교차로 띠를 정지선으로 오판 | 진입로에서 가까운 넓은 띠 | arming 구간(얇은 라인) 확보 |
| `ERROR:WRONG_DESTINATION` | 지도 순서/경로 오류 | `MapConfig.cpp` 간선 확인 |
| `ERROR:MISSION_TIMEOUT` (도착 직전) | 구간 시간 초과 | `ARRIVAL_END_MS`, `ARRIVAL_TIMEOUT_MS` 확인 |
| `ERROR:MISSION_TIMEOUT` (회전 직후) | 회전 시간 부족/과다 | `TURN_90_MS` 보정 |

## D. 안전 검증 (필수)

| # | 시나리오 | 기대 |
|---|---|---|
| D1 | 진압 중 수위 센서를 물 밖으로 | 1초 내 펌프 정지, `STATUS:WATER_REFILL` |
| D2 | 진압 중 `STOP` | 펌프, 모터 즉시 정지 |
| D3 | `PUMP_MAX_ON_MS` 초과 | 펌프 OFF -> 재시도 -> 3회 후 `RESULT:FAILED` |
| D4 | 부팅 시 펌프 | 절대 켜지지 않음 |
| D5 | 주행 중 라인 이탈 | 저속 크리프로 재탐색, 실패 시 구간 타임아웃 `ERROR:MISSION_TIMEOUT` |
| D6 | 지도 테이블에 연결 끊긴 노드 추가 | `ERROR:MAP_INVALID`, 출동 거부 |

## E. 미션 시뮬레이션 (호스트 자동)

`test/host/test_mission_sim.cpp`는 **실제 펌웨어 모듈**(RescueController, RouteDriver, BandDetector, ArrivalDetector, PumpController 등)을 Arduino shim(`test/host/shim`) 위에서 그대로 컴파일, 실행한다. 핀 계층만 시뮬레이션하므로, 상태 머신과 안전 로직이 실제 코드 그대로 검증된다.

```bash
./test/host/run_tests.sh
```

| 시나리오 | 검증 내용 |
|---|---|
| 정상 미션 | HOME -> HOUSE_3 -> 진압 -> SUCCESS -> 복귀 -> IDLE |
| 오신고 | 불꽃 없음 -> FALSE_ALARM -> 복귀 |
| 급수 | 물 부족 -> WATER_REFILL -> REFILL:DONE -> RETURN_TO_FIRE -> 재진압 |
| 긴급 정지 | STOP -> ERROR:STOPPED, `FIRE:` 거부, RESET 후 HOME 필요 |
| 빈 탱크 | 처음부터 물 없음 -> 펌프 절대 작동 안 함 |
| 위치 게이트 | HOME 전 `FIRE:` 거부 |
| 4개 집 왕복 | HOUSE_1~4 각각 전체 왕복 -> IDLE |
| 오프센터 불꽃 | 스윕 중 감지한 불꽃도 최소 분사 후 종료 |
| 펌프 재시도 | `PUMP_MAX_ATTEMPTS`까지 분사 후 `RESULT:FAILED` |
| 재시도 중 불꽃 소멸 | 재분사 없이 `RESULT:SUCCESS` |
| 도착 중 흰색 간격 | 짧은 흰색 간격을 도착으로 오판하지 않음 |

이 시뮬레이션이 실제로 잡아낸 버그:
- 도착 판정 시작 전 주입된 띠가 무시되던 문제
- 4단계 스윕 완료 후 `aiming_`가 해제되지 않아 영구 대기하던 문제
- `ArrivalDetector::begin()`이 `started_`를 세우지 않아 벤치 모드에서 띠가 전혀 카운트되지 않던 문제

## F. 회귀 방지 체크리스트

수정 후 매번:

```bash
./test/host/run_tests.sh
cd FireRescueRobot && arduino-cli compile --fqbn arduino:avr:uno .
for d in tests/*/; do arduino-cli compile --fqbn arduino:avr:uno "$d"; done
```

- [ ] 호스트 테스트 **887 checks, 0 failure** (6 스위트)
- [ ] 메인 스케치 컴파일, SRAM 70% 이하
- [ ] 테스트 스케치 7종 컴파일
- [ ] `delay()`가 `setup()`/테스트 스케치 외에 없음
- [ ] `loop()` 최상단에 물 부족 -> 펌프 OFF 존재
