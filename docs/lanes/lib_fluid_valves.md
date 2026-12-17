# 작업 폴더 lib_fluid_valves

범위: Fluids와 Fluids (Hydraulics)의 밸브·오리피스 (모든 유체 분야). 작업 번호 400–499. 규칙은 [README.md](README.md)에 있다.

## 진행

| 항목 | 값 |
|---|---|
| 전체 블록 | 132 |
| 끝난 블록 | 0 |
| Simscape 비교 대기 | 없음 |

## 제안 작업 순서 (같은 식 블록을 묶는다)

- 400 개구 면적 공통 식과 오리피스 (Orifice, Annular Leakage, Spool Orifice, Variable Overlapping, H Orifices 9개). 분야별 국부 조임 (Local Restriction) 블록을 다시 쓴다.
- 401 방향 제어 밸브 (IL)와 Hydraulics 방향 밸브 20개 (같은 개구 표).
- 402 방향 제어 밸브 (TL, G, MA, 2P). 401의 개구 식에 분야만 바꾼다.
- 403 유량 제어 밸브 (Ball, Gate, Needle, Poppet, 압력 보상), 모든 분야.
- 404 압력 제어 밸브 (Relief, Reducing, Compensator, Counterbalance), 모든 분야.
- 405 체크 밸브, 파일럿 체크, 셔틀, 온도 제어, 팽창 밸브.
- 406 밸브 작동기와 밸브 힘 (Fluids 2개, Hydraulics 11개, IL 4개).

작업 폴더 스레드가 식을 보고 묶음을 더 나누거나 합쳐도 된다. 바꾸면 이 목록을 고친다.

## 묶음 (라이브러리, 절, 그룹별 블록 수)

| 라이브러리 | 절 | 그룹 | 블록 |
|---|---|---|---|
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
