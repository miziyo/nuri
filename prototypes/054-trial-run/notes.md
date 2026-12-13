# 054 시운전: Simscape 공식 예제를 Nuri로 돌리기

2026-12-13 사용자 결정: 추가 패키지 없는 Simscape (Foundation 라이브러리)의 기본 블록으로 시운전한다.
지금 있는 블록으로 MATLAB R2026a의 Simscape 공식 예제를 Nuri 케이스로 옮겨 끝까지 돌리고,
결과와 계산 시간을 Simscape와 비교한다. 모자란 블록은 기존 블록 조합으로 메우거나 기록만 한다.

## 1. 절차

1. `openExample`로 예제를 내려받는다 (사용자 폴더 `Documents/MATLAB/Examples/R2026a/simscape`).
2. `make_netlists.m` → `netlist.m`: 깨끗한 기본 작업 공간에서 블록, 매개변수 (단위, 초기 목표의 활성 여부),
   물리 마디, 신호선을 `netlists/<모델>.txt`로 쓴다.
3. 넷리스트를 보고 Nuri 케이스 (`cases/*.toml`)를 손으로 쓴다. 마디 이름은 넷리스트의 마디 번호를 쓴다.
   반복 구조는 생성 스크립트로 만든다 (`make_iron_rod_segmented.py`, `make_motor_thermal.m`).
4. `references.m` (`trial_example.m`의 정의를 씀): Simscape 정밀 해 (RelTol = AbsTol = 1e-10, `_ref.csv`)와
   원래 설정 해 (`_ship.csv`)를 같은 출력 시각에서 Simscape 로그로 뽑는다.
5. `run_case.jl`로 Nuri를 rtol = atol = 1e-10에서 풀고 `compare.jl`로 비교한다.
6. `trial_alternating.jl`: `trial_timing.jl` (Nuri)과 `trial_timing.m` (Simscape)을 번갈아 잰다.

MathWorks 예제 데이터 (`motor_losses.mat`)와 그것으로 만든 케이스는 `local/`에 두고 커밋하지 않는다.

## 2. 예제와 블록 대응

| 예제 | Simscape 풀이기 | Nuri 케이스 | 빠진 블록과 대체 |
|---|---|---|---|
| Simple Mechanical System | ode15s | simple_mechanical.toml | 없음 (Repeating Sequence → repeating_sequence) |
| Mechanical System with Translational Hard Stop | ode15s | hard_stop.toml | 없음 |
| Mechanical Rotational System with Stick-Slip Motion | daessc | stick_slip.toml | 없음 |
| Mass-Spring-Damper with Controller | ode45 | msd_controller.toml | Discrete Pulse Generator → repeating_sequence (offset), PID Controller → state_space (2상태) |
| RC Circuit in Simulink and Simscape | ode15s | rc_circuit.toml | Pulse → repeating_sequence. Simulink 쪽 비교 회로 (TransferFcn)는 옮기지 않음 |
| Cascaded RC Circuit | ode15s | rc_cascaded.toml | 위와 같음 |
| Heat Conduction Through Iron Rod (Lumped) | daessc | iron_rod_lumped.toml | 없음 |
| Heat Conduction Through Iron Rod (Segmented, 9구간) | daessc | iron_rod_segmented.toml | 없음 |
| Motor Thermal Circuit | daessc | local/motor_thermal.toml | From File → repeating_sequence. 권선 손실 표는 184구간이라 블록 한도 100을 넘어서 두 블록 + sum |
| House Heating System | — | 못 만듦 | 온도 조절기: 50 s마다 실행하는 MATLAB Function (히스테리시스 18–23 °C). 기존 블록으로 정확히 못 만듦. ROADMAP 보류 항목 (Relay) |

## 3. 정확도 (Nuri rtol = atol = 1e-10 대 Simscape 1e-10)

오차는 변수별 max|차이|를 그 변수의 범위로 나눈 값의 최댓값이다.

| 예제 | Nuri − Simscape 정밀 | Simscape 원래 설정 − Simscape 정밀 | 메모 |
|---|---|---|---|
| Simple Mechanical | 3.6e-9 | 2.4e-3 | |
| Hard Stop | 3.1e-8 | 2.4e-2 | |
| Stick-Slip | 8.1e-6 | 2.1e-1 | Nuri 1e-12와 1e-10의 차이 1.7e-4 rad/s, Simscape 정밀 해와 2.2e-3 rad/s. 차이는 주로 Simscape 정밀 해 쪽 |
| PID 제어 | 3.2e-10 | 1.6e-5 | |
| RC | 4.1e-9 | 1.2e-3 | 비교 변수는 단자 전압 v (직렬 저항 1e-6 Ω 포함) |
| Cascaded RC | 5.1e-10 | 5.6e-4 | |
| 철 막대 (집중) | 2.2e-7 | 해석해 대비 0.037 K | 해석해 대비 오차: Nuri 1.7e-7 K, Simscape 1e-10 7.5e-6 K |
| 철 막대 (9구간) | 2.1e-7 | 2.1e-3 | 집중 질량과 같은 크기라서 Simscape daessc 쪽 오차로 봄 |
| Motor Thermal | 9.7e-8 | 7.1e-4 | |

## 4. 계산 시간

10회차 교대 측정 (2026-12-13, `results/timing/cycles10/`). 허용 오차는 rtol = atol = 1e-3 (예제 원래 값)과 1e-6,
최대 간격은 예제 원래 값이다. Simscape는 두 출력 방식을 잰다.
- grid: Nuri와 같은 출력 시각을 지정한다. Simulink는 그 시각마다 걸음을 자른다.
- native: 예제 원래 방식 (RefineOutputTimes). 빠르지만 걸음 사이를 선형 보간한 값의 오차가 크다.

비는 Nuri 시간 ÷ (grid와 native 중 짧은 Simscape 시간)이고, 회차별 비의 중앙값이다.
아래 표는 쌍 BDF ↔ ode15s의 값이다 (NDF ↔ ode15s도 거의 같다).

| 예제 | 1e-3 비 | 1e-6 비 | 1을 넘은 회차 | Nuri 시간 (1e-3) | Simscape grid / native (1e-3) |
|---|---|---|---|---|---|
| 철 막대 (집중) | 0.064 | 0.070 | 0 | 0.16 ms | 3.7 / 2.4 ms |
| 철 막대 (9구간) | 0.093 | 0.120 | 0 | 0.78 ms | 11.5 / 8.3 ms |
| Stick-Slip | 0.203 | 0.199 | 0 | 7.2 ms | 47 / 35 ms |
| Hard Stop | 0.516 | 0.316 | 0 | 5.4 ms | 75 / 10.5 ms |
| Simple Mechanical | 0.472 | 0.458 | 0 | 3.0 ms | 14.5 / 6.4 ms |
| RC | 0.489 | 0.468 | 0 | 1.0 ms | 9.3 / 2.1 ms |
| Cascaded RC | 0.459 | 0.452 | 0 | 1.2 ms | 10.2 / 2.6 ms |
| PID 제어 | 2.868 | 3.141 | 10 | 9.1 ms | 8.7 / 3.2 ms |
| Motor Thermal | 2.309 | 1.127 | 10 | 22.5 ms | 10.1 / 9.6 ms |

- PID 제어의 DOPRI5 ↔ ode45 비는 3.85 (1e-3), 4.12 (1e-6)다.
- daessc를 고르는 예제의 BDF ↔ daessc 비 (참고): Stick-Slip 0.114 / 0.052, Motor Thermal 2.34 / 1.54.
- 같은 허용 오차에서 Nuri의 오차는 Simscape grid와 비슷하고 native보다 작다. 예: Simple Mechanical 1e-3에서
  Nuri 3.6e-3, grid 2.4e-3, native 0.23.

## 5. 찾은 점

1. **밀집 풀이 회로망의 가짜 대수 루프 (PID 제어가 느린 원인).** 출력이 입력에 직접 의존하는지는 희소 풀이 경로
   (`network_dependencies(block, ::SparseNetworkSolver)`)에서만 분석한다. 밀집 풀이 (작은 회로망의 기본값)는
   입력이 있으면 직접 통과로 본다 (`network_block.jl`의 `has_direct_feedthrough`). 그래서 오차 → PID (직접 통과
   D = 2200) → 회로망 → 오차가 대수 루프로 묶여, 평가마다 루프를 반복해서 푼다.
   진단: 같은 케이스에 `linear_solver = "sparse"`를 주면 루프가 없어지고 9.4 ms → 1.25 ms, 출력 차이 2.4e-10.
   1.25 ms는 Simscape native 3.2 ms보다 빠르다 (한 번 측정, 교대 측정 아님).
2. **꺾은선 입력의 꺾이는 점마다 풀이 재시작 (Motor Thermal이 느린 원인).** `repeating_sequence`는 구간 경계마다
   끝내는 사건을 만든다 (`IndexedSignalSource`). 손실 표 세 열의 경계가 309개라서 BDF가 309번 처음 차수로 다시
   시작한다. 진단: 손실을 상수로 두면 22 ms → 1.5 ms. Simulink From File은 값이 연속인 꺾임에서 걸음을 멈추지 않는다.
3. **모자란 신호 블록.** Simulink 쪽 블록이라서 Foundation 범위 밖이지만 예제를 옮기려면 필요했다.
   - Discrete Pulse Generator: `repeating_sequence` (offset)로 정확히 만들었다.
   - PID Controller (연속, 필터): `state_space` 2상태로 정확히 만들었다.
   - From File / 시간 표: `repeating_sequence`의 구간 한도 100 때문에 두 블록 + sum으로 만들었다.
   - Simulink Transfer Fcn (일반 다항식): Nuri `transfer_function`은 Simscape PS 형식 (lag, lead-lag)뿐이다.
     `state_space`로 대신할 수 있다. 이번에는 Simulink 쪽 비교 회로라서 옮기지 않았다.
   - House Heating 온도 조절기 (50 s마다 실행하는 MATLAB Function): 기존 블록으로 정확히 못 만든다.
4. **케이스의 모르는 키를 조용히 무시한다.** `[simulation]`에 `max_step`을 썼는데 오류 없이 무시되었다
   (바른 키는 `maximum_step`). 넷리스트와 결과를 비교하다 찾았다.
5. **Simscape 정밀 해의 한계.** daessc (철 막대)와 Stick-Slip은 RelTol = AbsTol = 1e-10에서도 Nuri보다 덜 정확했다
   (해석해 대비 7.5e-6 K 대 1.7e-7 K, Stick-Slip 자기 수렴 비교). 비교 판정에 Simscape 정밀 해를 쓸 때 이 크기를 넘는
   차이만 문제로 본다.
