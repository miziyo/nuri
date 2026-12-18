# 402 — 방향 제어 밸브 (IL 6개, Hydraulics 14개)

## 식의 출처

- 경로마다 오리피스 식 (400의 IL, H 식)과 열림 h = h₀ + s u (스풀 위치 u)를 쓴다. Simscape 문서의 방향 밸브 설명을 기억으로 다시 썼다.
- 4방향 경로: P→A (h₀_PA + u), P→B (h₀_PB − u), A→T (h₀_AT − u), B→T (h₀_BT + u).
- IL 경로 면적은 매끈한 선형 (400과 같은 λ_s 식) 또는 면적 표, H 경로 면적은 h_max에서 자른 선형 또는 면적 표다.
- **가정 (확인 대기):** 4-Way Directional Valve A~K의 가운데 연결 (`FOUR_WAY_CENTER_CONNECTIONS`), 6-Way Directional Valve A의 우회 경로 C→D,
  Solenoid Valve (IL)의 1차 지연 열림 모델, 4-Way 2-Position (IL)의 기본 h₀. PC 큐의 매개변수 CSV와 `.ssc`로 대조한다.

## 블록

| Simscape 블록 | Nuri |
|---|---|
| 2-Way Directional Valve (IL) | `TwoWayDirectionalValveIL` |
| 3-Way Directional Valve (IL) | `ThreeWayDirectionalValveIL` |
| 4-Way 2-Position Directional Valve (IL) | `FourWayTwoPositionValveIL` |
| 4-Way 3-Position Directional Valve (IL) | `FourWayThreePositionValveIL` |
| M-Way N-Position Directional Valve (IL) | `MWayNPositionValveIL` (경로를 직접 준다) |
| Solenoid Valve (IL) | `SolenoidValveIL` (상태: 정규화 열림) |
| 2-Way, 3-Way, 4-Way Directional Valve | `TwoWayDirectionalValveH`, `ThreeWayDirectionalValveH`, `FourWayDirectionalValveH` |
| 4-Way Directional Valve A, B, C, D, E, F, G, H, K | `FourWayDirectionalValveVariantH(; variant)` |
| 4-Way Ideal Valve | `FourWayIdealValveH` |
| 6-Way Directional Valve A | `SixWayDirectionalValveAH` |

공통 틀: `ValvePath`, `PathArea`, `SpoolValveIL`, `SpoolValveH` (다음 작업의 다른 분야 방향 밸브도 같은 경로 구조를 쓴다).

## 시험

- 단위 시험: 경로 유량을 시험 파일의 식과 비교, 포트 유량 합 0 (질량 보존), 야코비안 차분, 매개변수 오류.
- D1 (IL 4방향 3위치), D2 (H 4방향 K): 공급 → 밸브 → 체적실 A, B (서로 누설) → 탱크. 손으로 쓴 상태 방정식 기준해.

## 범위 밖

- Cartridge Valve Insert 두 개와 Hydraulically Operated Remote Control Valve는 파일럿 압력으로 열리는 밸브라서 405 (압력 제어)로 옮긴다.
