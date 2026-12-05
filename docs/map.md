# 맵 구성

중앙 세로 축(`C_CENTER - B_CENTER - A_CENTER`)을 기준으로 A열과 B열 가로 도로가 뻗어 있는 트리 구조임.  
`H4`와 `H6`, `H5`와 `H7`은 서로 연결되지 않은 별도 막다른 길임.  
급수소(서쪽)와 소방서(동쪽)는 맨 아래 중앙 교차로(`JUNCTION_C_CENTER`)에 붙어 있음.

HOME에서 서쪽으로 출발하면 첫 교차로 `JUNCTION_C_CENTER`에서 오른쪽(북쪽)으로 꺾어 중앙 축으로 올라감.

```text
H1      H2      H3
|       |       |
A_L --- A_C --- A_R   (A)
|       |       |
H4      |       H5
        |
H6      |       H7
|       |       |
B_L --- B_C --- B_R   (B)
|       |       |
H8      |       H9
        |
급수 -- C_C --- Home
```

## 노드 (18개)

- `FIRE_STATION` (Home)
- `WATER_STATION` (급수)
- `JUNCTION_A_LEFT`, `JUNCTION_A_CENTER`, `JUNCTION_A_RIGHT`
- `JUNCTION_B_LEFT`, `JUNCTION_B_CENTER`, `JUNCTION_B_RIGHT`
- `JUNCTION_C_CENTER`
- `HOUSE_1` ~ `HOUSE_9`

## 배치

- A열 위쪽(북): `HOUSE_1`(좌), `HOUSE_2`(중), `HOUSE_3`(우)
- A열 아래쪽(남): `HOUSE_4`(좌), `HOUSE_5`(우)
- B열 위쪽(북): `HOUSE_6`(좌), `HOUSE_7`(우)
- B열 아래쪽(남): `HOUSE_8`(좌), `HOUSE_9`(우)
- C열(하단): `WATER_STATION`(서), `FIRE_STATION`(동)

## 간선 (17개)

- `FIRE_STATION` - `JUNCTION_C_CENTER`, `WEST`
- `WATER_STATION` - `JUNCTION_C_CENTER`, `EAST`
- `JUNCTION_C_CENTER` - `JUNCTION_B_CENTER`, `NORTH`
- `JUNCTION_B_LEFT` - `JUNCTION_B_CENTER`, `EAST`
- `JUNCTION_B_CENTER` - `JUNCTION_B_RIGHT`, `EAST`
- `JUNCTION_B_LEFT` - `HOUSE_6`, `NORTH`
- `JUNCTION_B_LEFT` - `HOUSE_8`, `SOUTH`
- `JUNCTION_B_RIGHT` - `HOUSE_7`, `NORTH`
- `JUNCTION_B_RIGHT` - `HOUSE_9`, `SOUTH`
- `JUNCTION_B_CENTER` - `JUNCTION_A_CENTER`, `NORTH`
- `JUNCTION_A_LEFT` - `JUNCTION_A_CENTER`, `EAST`
- `JUNCTION_A_CENTER` - `JUNCTION_A_RIGHT`, `EAST`
- `JUNCTION_A_LEFT` - `HOUSE_1`, `NORTH`
- `JUNCTION_A_LEFT` - `HOUSE_4`, `SOUTH`
- `JUNCTION_A_CENTER` - `HOUSE_2`, `NORTH`
- `JUNCTION_A_RIGHT` - `HOUSE_3`, `NORTH`
- `JUNCTION_A_RIGHT` - `HOUSE_5`, `SOUTH`

## 도착

모든 목적지 도착 코드는 0임. 진입로 끝(라인 끝)이나 진입로를 가로지르는 정지선에서 도착 처리함.

## 규칙

- 목적지는 출구가 하나인 막다른 길이어야 함.
- 간선은 한 번만 등록함. 양방향으로 해석됨.
- 같은 노드에서 같은 방향 간선은 중복되면 안 됨.
- 도착 코드 0은 여러 목적지가 같이 써도 됨. 0이 아닌 코드는 중복되면 안 됨.

부팅 시 연결성, leaf 규칙, 방향 중복, 도착 코드를 검사함. 실패하면 `ERROR:MAP_INVALID`를 보내고 출동하지 않음.
