# 모듈별 벤치 테스트

각 스케치는 시리얼 9600bps로 자체 판정(`RESULT: PASS` / `INCOMPLETE`)을 출력합니다.
PASS를 받은 모듈만 다음 단계로 넘어갑니다.

| 스케치 | 모듈 | 핵심 배선 | 판정 |
|---|---|---|---|
| `01_line_array` | HW-871 5채널 라인 | VCC/GND, OUT1~5 -> A0~A4 | PASS/INCOMPLETE |
| `02_flame` | KY-026 불꽃 | 5V, GND, DO -> D8 | PASS/INCOMPLETE |
| `03_water` | 수위 센서 | 5V, GND, 신호 -> A5 | PASS/INCOMPLETE |
| `05_motors` | 구동 서보 2개 | 신호 -> D12/D13 | 수동 관찰 |
| `06_pump` | 릴레이/펌프 | 5V, GND, IN -> D6 | PASS/FAIL |
| `07_timing` | 라인/교차로 타이밍 | 라인 센서와 동일 | OK/TOO SHORT |
| `08_bluetooth` | HC-06 | TXD -> D0, RXD -> D1 | 수동 관찰 |

## 공통

```bash
cd tests/01_line_array
arduino-cli compile --fqbn arduino:avr:uno .
arduino-cli upload --fqbn arduino:avr:uno -p /dev/cu.usbmodemXXXX .
```

- `tests/*/src`는 `FireRescueRobot/src`를 가리키는 심볼릭 링크입니다.
  링크가 없으면 다음으로 복구합니다.

```bash
for d in tests/*/; do ln -sfn ../../FireRescueRobot/src "$d/src"; done
```

