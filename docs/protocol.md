# 통신 프로토콜 - HC-06 / 9600bps

모든 메시지는 **줄바꿈(`\n`)으로 끝난다.** 수신 시 `\r`은 무시하므로 `\r\n`도 동작한다.  
최대 32바이트/줄, 명령 큐 4개.

## 1. 스마트폰 -> 소방차

| 명령 | 의미 | 상태 제약 |
|---|---|---|
| `FIRE:HOUSE_1` ... `FIRE:HOUSE_9` | 화재 신고 | `IDLE` + 위치 확인(`HOME`) 상태에서만 |
| `STOP` | 긴급 정지 | 항상 |
| `STATUS` | 현재 상태 1회 요청 | 항상 |
| `RESET` | 오류 해제 -> `IDLE` | 항상 |
| `HOME` | 위치 기준 설정 (소방서, 서쪽) | 항상 |
| `REFILL:DONE` | 급수 완료 | `WATER_REFILL` 대기 중에만 |
| `DBG:1` / `DBG:0` | 디버그 로그 ON/OFF | 항상 |
| `SIM:*` | 벤치 시뮬레이션 | `SIMULATION_ENABLED=true`일 때 |

### 시뮬레이션 명령 (벤치 전용)

| 명령 | 효과 |
|---|---|
| `SIM:JUNCTION` | 교차로 이벤트 1회 주입 |
| `SIM:LINE:0..31` | 라인 마스크 강제 (bit0=좌, 1=검정) |
| `SIM:LINE:255` | 실제 센서로 복귀 |
| `SIM:FLAME:0/1/2/3` | 없음 / 감지 (1, 2, 3 모두 감지로 처리) |
| `SIM:WATER:0/1` | 정상 / 물 부족 |
| `SIM:BAR` | 도착 띠 1개 주입 |
| `SIM:END` | 진입로 끝 주입 (도착 판정 실행) |
| `SIM:CLEAR` | 모든 강제값 해제 |
| `BENCH:0/1` | 벤치 모드 OFF/ON (라인 추적, 이탈 판정 비활성) |

## 2. 소방차 -> 스마트폰

| 메시지 | 시점 |
|---|---|
| `STATUS:IDLE` | 부팅 완료 / 복귀 완료 / RESET |
| `ACK:HOUSE_n` | 신고 접수 |
| `STATUS:DISPATCH` | 출동 시작 |
| `STATUS:FIRE_CHECK` | 집 도착, 화재 확인 |
| `STATUS:SUPPRESS` | 진압 시작/재개 |
| `STATUS:WATER_REFILL` | 급수지역 이동 및 대기 |
| `STATUS:RETURN_TO_FIRE` | 화재 현장 복귀 주행 |
| `RESULT:SUCCESS` | 진압완료 |
| `RESULT:FAILED` | 진압실패 |
| `RESULT:FALSE_ALARM` | 오신고 |
| `STATUS:RETURN` | 소방서 복귀 |
| `ERROR:<code>` | 오류 |

### ERROR 코드

| 코드 | 의미 | 복구 |
|---|---|---|
| `BAD_COMMAND` | 알 수 없는/깨진 명령 | 없음 (계속 동작) |
| `BUSY` | 현재 상태에서 허용되지 않는 명령 | 없음 |
| `POSITION_UNKNOWN` | `HOME` 전 출동 시도 | `HOME` |
| `NO_ROUTE` | 경로 계산 실패 | `HOME` 후 재시도 |
| `MAP_INVALID` | 지도 테이블 검증 실패 | 코드 수정 |
| `WRONG_DESTINATION` | 도착 코드 불일치 | `HOME` |
| `MISSION_TIMEOUT` | 임무 전체/구간 시간 초과 | `HOME` |
| `REFILL_TIMEOUT` | 급수 대기 시간 초과 -> `RESULT:FAILED` | `HOME` |
| `STOPPED` | `STOP` 수신 | `RESET` |

## 3. 디버그 로그

`DBG:` 접두사로 전송하며 기본값은 ON이다. 소음이 크면 `DBG:0`.

| 예시 | 의미 |
|---|---|
| `DBG:MAP=OK` | 지도 검증 통과 |
| `DBG:POSITION=HOME` | 위치 기준 설정됨 |
| `DBG:PUMP=RETRY` | 펌프 재시도 |
| `DBG:REFILL=WAIT` | 급수 대기 시작 |
| `DBG:REFILL=DONE` | 급수 완료 |
| `DBG:SAFETY=PUMP_OFF` | 물 부족으로 펌프 차단 |

## 4. 사용 순서 (정상 시나리오)

```
(로봇을 소방서에 서쪽으로 놓는다)
-> HOME
<- STATUS:IDLE
-> FIRE:HOUSE_3
<- ACK:HOUSE_3
<- STATUS:DISPATCH
<- STATUS:FIRE_CHECK
<- STATUS:SUPPRESS
<- RESULT:SUCCESS
<- STATUS:RETURN
<- STATUS:IDLE
```

## 5. 오류 시나리오

```
-> FIRE:HOUSE_3          (HOME 전)
<- ERROR:POSITION_UNKNOWN

-> HOME
-> FIRE:HOUSE_0
<- ERROR:BAD_COMMAND

-> HOME
-> FIRE:HOUSE_2
<- ACK:HOUSE_2
<- STATUS:DISPATCH
<- ERROR:MISSION_TIMEOUT
-> HOME                  (로봇을 다시 소방서에 놓고)
```
