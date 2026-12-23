# 176: 남은 블록의 Simscape 직접 비교 (7차)

날짜: 2026-12-24. MATLAB/Simscape R2026a, 개발 PC.

## 한 일

- 앞의 묶음 (170~175)에 없던 시험 모델과 블록 14개를 Simscape로 풀어 기록했다.
- 스크립트: `benchmarks/matlab/simscape_lib_remaining.m`. Nuri 쪽 비교: `benchmarks/compare/simscape_remaining.jl`.
- 기록: `benchmarks/data/simscape_lib_electrical_three_phase_*.csv`, `simscape_lib_absolute_reference_*.csv`, `simscape_lib_valve_actuators_*.csv`. 허용 오차는 상대 1e-10, 절대 1e-12다.
- 판정 한계는 열마다 최댓값으로 나눈 오차 1e-5다. 한계, fixture, Julia 소스는 바꾸지 않았다.
- 허용 오차를 10배 줄인 다시 풀기는 하지 않았다.

## 결과 (14개: 통과 10, 차이 4)

| 사례 | 블록 | 최대 오차 | 판정 |
|---|---|---|---|
| 306b T1 | Voltage Source, Wye-Connected Load | 1.0e-9 | 통과 |
| 306b T2 | Voltage Source (고조파), Delta-Connected Load, Delta Reference | 1.3e-2 | 차이 |
| 306b T3 | Current Source, RLC, Grounded Neutral | 1.5e-9 | 통과 |
| 306b T4 | Controlled Voltage Source, RLC, Wye-Connected Load | 4.1e-9 | 통과 |
| 306b T5 | Controlled Current Source, Phase Permute, Electrical Reference | 3.7e-15 | 통과 |
| 306b T6 | Phase Splitter, Open Circuit, Floating Neutral | 3.7e-15 | 통과 |
| N1 (새 사례) | Neutral Port, RLC, Controlled Voltage Source | 1.0e-9 | 통과 |
| G1 | Absolute Reference (G) | 2.3e-16 | 통과 |
| MA1 | Absolute Reference (MA) | 2.3e-16 | 통과 |
| P1 | Absolute Reference (2P) | 6.8e-5 | 차이 (압력은 2.3e-16) |
| FF1 | Spool Orifice Flow Force (IL), 양의 방향 | 1.4e-3 | 차이 |
| FF2 | Spool Orifice Flow Force (IL), 음의 방향 | 1.7e-3 | 차이 |
| PA1 | Proportional Valve Actuator | 1.4e-9 | 통과 |
| PA2 | Proportional Valve Actuator (행정에서 잘림) | 1.2e-9 | 통과 |

## 차이의 원인

| 번호 | 사례 | 원인 | 확인 | 상태 |
|---|---|---|---|---|
| 1 | T2 | 병렬 RC 부하의 기생 직렬 저항 0.1 Ω이 Simscape에서는 병렬 묶음 (R과 C) 전체 앞에 있다. Nuri는 축전기에만 붙인다 | 기준식 5.3e-10 (`176-reference-changes.diff`) | 결정 대기 |
| 2 | FF1, FF2 | Simscape는 분류 각에 쓰는 열림도 매끈하게 한다 (면적과 같은 식). Nuri는 0에서 바로 자른다. 그래서 열리기 시작하는 곳에서만 다르다 | 매끈한 열림을 넣은 식 3.4e-15, 2.7e-15 | 결정 대기 |
| 3 | P1 | 물성 표의 차이다. 온도 293.15 K를 내부 에너지로 바꾸면 Simscape가 5.7 J/kg (온도로 1.4 mK) 작다. 기준점 블록의 차이가 아니다 | 내부 에너지로 상태를 정하면 두 도구의 내부 에너지가 같다. 온도로 정하면 차이의 부호가 온도에 따라 바뀐다 (283, 293, 303, 323 K에서 0.0, −5.7, −11.0, +5.5 J/kg) | 받아들임 |

- 3번 확인에서 본 것: 2상 절대 기준점의 온도는 0 K가 아니다. 293.15 K 상태를 기준점과 비교하면 Simscape는 26.86 K, Nuri는 26.57 K다. 둘 다 물성 표를 내부 에너지 0까지 늘린 값이라 물리적인 뜻이 없다. 2상에서는 기준점과의 온도 차이를 쓰지 않는 편이 좋다.
- T4의 부하 축전기는 Simscape 기본값에서 24 kV 정상 상태로 시작한다. 시험 모델은 0에서 시작하므로 `Vmag0`을 0으로 두었다. Nuri에는 이 처음값 인자가 없다.

## 이미 기록이 있어 다시 하지 않은 블록

| 블록 | 기록 |
|---|---|
| Synchronous Machine GENTPJ (312a J1, J2), Model 2.1 (T1, T2), Induction Machine (Single-Phase) (U1~U3) | 173의 4차 ④ `simscape_lib_electrical_synchronous_machines_subtransient_*`, `..._induction_machine_single_phase_*`. J1, J2는 통과다 |
| Loaded-Contact Rotational Friction | `simscape_clutch_C5.csv` (C4도 이 블록으로 풀었다) |
| Rotational World (AB) | `simscape_ab_rotational_A1~A3`, `simscape_ab_pb_*` 등 |
| Translational World (PB) | `simscape_pb_translational_P1~P3`, `simscape_ab_pb_*` 등 |
| Translational Spacer (PB) | `simscape_ab_pb_friction_stop_*` (벽 간격으로 쓴다) |
| 3-Zone Pipe (2P) | main의 `simscape_lib_fluid_systems_three_zone_pipe_2p_Z1, Z2` (유체 시스템 담당이 기록했다) |
| Receiver Accumulator (2P) | main의 `simscape_lib_fluid_systems_receiver_accumulator_2p_RA1, RA2` (유체 시스템 담당이 기록했다) |

## 비교하지 못한 것

| 대상 | 이유 |
|---|---|
| 032 C6 (Loaded-Contact Rotational Friction을 고정점에 연결) | 브레이크가 고정점에 잠기는 순간 (2.216 s) Simscape의 초기화가 실패한다. 이번에 다시 풀어 확인했다. 같은 블록은 C5가 덮는다 |

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| T4의 첫 전류가 16.7 kA | 부하 축전기가 24 kV에서 시작했다 | `Vmag0`을 0으로 했다 | 해결 |
| 비례 밸브 작동기를 풀 수 없음 (175에서 비교 못 함) | 물리 신호만 있고 회로가 없다 | 명령을 전압 원천과 전압 센서로 지나게 했다 | 우회 |
| 남은 블록 목록에 이미 기록된 블록이 들어 있음 | `comparison_coverage.jl`은 벤치마크 이름과 기록 파일 이름이 같을 때만 기록으로 센다 | 스크립트와 기록을 직접 찾아 위 표에 적었다. 그 도구는 바꾸지 않았다 | 받아들임 |
