# 작업 폴더 lib_fluid_valves

범위: Fluids와 Fluids (Hydraulics)의 밸브·오리피스 (모든 유체 분야). 작업 번호 400–499. 규칙은 [README.md](README.md)에 있다.

## 진행

| 항목 | 값 |
|---|---|
| 전체 블록 | 132 |
| 끝난 블록 | 131 |
| Simscape 비교 대기 | 400 (V1, V2), 402 (D1, D2). 매개변수 이름표는 PC 폴더 `local/ssc/lib_fluid_valves_block_parameters.csv`에 있다 (2026-12-18, 132블록) |

## 제안 작업 순서 (같은 식 블록을 묶는다)

- 400 개구 면적 공통 식과 오리피스 (IL 4개, H Orifices 9개). 끝.
- 401 분야별 Orifice (G, TL, MA, 2P)와 Flow Coefficient Parameterized Valve (TL). 끝.
- 402 방향 제어 밸브 IL 6개 (2W, 3W, 4W2P, 4W3P, MwNp, Solenoid)와 Hydraulics 14개. 끝. Cartridge 2개와 Remote Control Valve는 408로.
- 403 방향 제어 밸브 (G 3, TL 4, MA 4, 2P 2). 끝.
- 404 유량 제어 밸브 (Ball, Gate, Needle, Poppet) 16개. 끝.
- 405 압력 제어 밸브 (Relief, Check, Reducing, Compensator) 22개. 끝.
- 406 파일럿 체크, 카운터밸런스, 3방향 감압, 셔틀 12개. 끝.
- 408 압력 보상 유량 밸브 4개, 온도 제어 3개 (G, TL, MA), Cartridge Valve Insert 3개 (IL, H, H 원뿔) 끝. 남은 것: Flow Divider, Flow Divider-Combiner (H), Thermostatic Expansion Valve (2P), Hydraulically Operated Remote Control Valve (H)는 .ssc 뒤 (원격 제어 밸브는 409에서 끝).
- 407 밸브 작동기와 힘 8개 끝.
- 409 원격 제어 밸브, 힘 블록 2개, 작동기 5개, 서보 실린더 2개 (10개) 끝. H 밸브 기본값을 Simscape 매개변수표와 압력비 층류 전이로 맞춤. Simscape R2026a 수치로 대조.
- 410 Flow Divider, Flow Divider-Combiner (H) 끝. 남은 1개: Thermostatic Expansion Valve (2P) (물로 Simscape 기준값을 잰 뒤).

작업 폴더 스레드가 식을 보고 묶음을 더 나누거나 합쳐도 된다. 바꾸면 이 목록을 고친다.

## 묶음 (라이브러리, 절, 그룹별 블록 수)

| 라이브러리 | 절 | 그룹 | 블록 |
|---|---|---|---|
| 400 오리피스 | 13 | (이 PR) | 대기 |
| Simscape Fluids (Hydraulics) | Orifices | - | 9 |
| Simscape Fluids (Hydraulics) | Valves | Directional Valves | 20 |
| Simscape Fluids (Hydraulics) | Valves | Flow Control Valves | 9 |
| Simscape Fluids (Hydraulics) | Valves | Pressure Control Valves | 4 |
| Simscape Fluids (Hydraulics) | Valves | Valve Actuators | 9 |
| Simscape Fluids (Hydraulics) | Valves | Valve Forces | 2 |
| Simscape Fluids | Gas | Valves & Orifices / Directional Control Valves | 5 |
| Simscape Fluids | Gas | Valves & Orifices / Flow Control Valves | 4 |
| Simscape Fluids | Gas | Valves & Orifices | 1 |
| Simscape Fluids | Gas | Valves & Orifices / Pressure Control Valves | 2 |
| Simscape Fluids | Isothermal Liquid | Valves & Orifices / Directional Control Valves | 9 |
| Simscape Fluids | Isothermal Liquid | Valves & Orifices / Flow Control Valves | 7 |
| Simscape Fluids | Isothermal Liquid | Valves & Orifices / Orifices | 4 |
| Simscape Fluids | Isothermal Liquid | Valves & Orifices / Pressure Control Valves | 5 |
| Simscape Fluids | Isothermal Liquid | Valves & Orifices / Valve Actuators & Forces | 4 |
| Simscape Fluids | Moist Air | Valves & Orifices / Directional Control Valves | 6 |
| Simscape Fluids | Moist Air | Valves & Orifices / Flow Control Valves | 4 |
| Simscape Fluids | Moist Air | Valves & Orifices | 1 |
| Simscape Fluids | Moist Air | Valves & Orifices / Pressure Control Valves | 3 |
| Simscape Fluids | Thermal Liquid | Valves & Orifices / Directional Control Valves | 6 |
| Simscape Fluids | Thermal Liquid | Valves & Orifices | 2 |
| Simscape Fluids | Thermal Liquid | Valves & Orifices / Flow Control Valves | 3 |
| Simscape Fluids | Thermal Liquid | Valves & Orifices / Pressure Control Valves | 4 |
| Simscape Fluids | Two-Phase Fluid | Valves & Orifices / Directional Control Valves | 3 |
| Simscape Fluids | Two-Phase Fluid | Valves & Orifices / Flow Control Valves | 1 |
| Simscape Fluids | Two-Phase Fluid | Valves & Orifices | 1 |
| Simscape Fluids | Two-Phase Fluid | Valves & Orifices / Pressure Control Valves | 2 |
| Simscape Fluids | Valve Actuators | - | 2 |

## 끝난 작업

| 작업 | 블록 수 | 병합 | Simscape 비교 |
|---|---|---|---|
| 400 오리피스 | 13 | PR 대기 | 대기 (CSV 없음) |
| 401 분야별 오리피스 | 5 | PR 대기 | 국부 조임과 동치 시험으로 대신함 |
| 402 방향 밸브 | 20 | PR 대기 | 대기 (CSV 없음) |
| 403 분야별 방향 밸브 | 13 | PR 대기 | 국부 조임과 동치 시험으로 대신함 |
| 404 유량 제어 밸브 | 16 | PR 대기 | F1 (IL), F2 (H) 손으로 쓴 식 기준해 |
| 405 압력 제어 밸브 | 22 | PR 대기 | P1 (IL), P2 (H) 손으로 쓴 식 기준해 |
| 406 경로 압력 밸브 | 12 | PR 대기 | C1 (IL), C2 (H) 손으로 쓴 식 기준해 |
| 407 밸브 작동기와 힘 (1차분) | 8 | PR 대기 | 해석해 (1차 지연) |
| 408 압력 보상 유량 밸브 (1차분) | 4 | PR 대기 | 손으로 쓴 식 (단위 시험) |
| 408 온도 제어 밸브 | 3 | PR 대기 | 국부 조임과 동치 시험 |
| 408 카트리지 밸브 삽입체 | 3 | PR 대기 | 손으로 쓴 식 (단위 시험) |
| 409 원격 제어 밸브, 힘, 작동기, 서보 실린더 | 10 | PR #27 병합 | Simscape R2026a 수치 (PC) |
| 410 분배 밸브 | 2 | PR 대기 | Simscape R2026a 수치 (PC) |
