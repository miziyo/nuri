# 055a — 전기 블록 12개: 기준·개방 소자, 이상 두 단자쌍, 연산 증폭기, 제어 원천

먼저 `AGENTS.md`, `ROADMAP.md`의 "2단계 작업" 표와 "남은 Foundation 블록 순서", `docs/tasks/017b-electrical-network.md`(회로망 미지수와 식, 부품 인터페이스, 전기 부품, 벤치마크 형식), `packages/NuriNetwork/src/local_view.jl`(조립 도우미), `packages/NuriNetwork/src/electrical_passive.jl`, `packages/NuriNetwork/src/electrical_sources.jl`, `packages/NuriNetwork/src/electrical_sensors.jl`, `packages/NuriNetwork/src/thermal_elements.jl`(`ThermalMass`, `PerfectInsulator`, `InfiniteThermalResistance`: 포트 하나 부품과 빈 부품의 본보기), `packages/NuriNetwork/src/network_case.jl`(CLI 키 표), `benchmarks/magnetic_fixtures.jl`, `benchmarks/bench_magnetic.jl`, `benchmarks/compare/magnetic_work_precision.jl`(fixture, 벤치마크, 속도 측정 형식)를 읽는다.

참고 (시제품은 코드 규칙을 따르지 않는다. 동작은 이 명세의 글을 따른다):
- `prototypes/055a-electrical/components.jl`: 시제품 부품 12개 (해석적 Jacobian 포함).
- `prototypes/055a-electrical/circuits.jl`: 시험 회로 A1~A11과 해석해.
- `prototypes/055a-electrical/measure.jl`: 오차 측정.
- `benchmarks/matlab/simscape_electrical_twoports.m`: Simscape 시험 회로. `benchmarks/matlab/simscape_electrical_twoports_timing.m`: Simscape 속도 측정.
- `benchmarks/data/simscape_electrical_twoports_A*.csv` (Simscape 결과), `benchmarks/data/electrical_twoports_reference_A*.csv` (해석해, 시제품 `circuits.jl`로 씀).

이 명세에 쓰지 않은 017b~054의 규칙은 그대로 둔다.

## 목표

Simscape Foundation 전기 블록 중 상태 전환이나 비선형이 없는 12개를 만든다 (2026-12-13 사용자 결정: 남은 Foundation 블록을 순서대로, ① 전기 묶음의 앞부분).

| Simscape 블록 | Nuri 부품 | CLI `type` |
|---|---|---|
| Floating Reference | `FloatingReference` | `floating_reference` |
| Gyrator | `Gyrator` | `gyrator` |
| Ideal Transformer | `IdealTransformer` | `ideal_transformer` |
| Infinite Resistance | `InfiniteResistance` | `infinite_resistance` |
| Open Circuit | `OpenCircuit` | `open_circuit` |
| Op-Amp | `OpAmp` | `op_amp` |
| Rotational Electromechanical Converter | `RotationalElectromechanicalConverter` | `rotational_electromechanical_converter` |
| Translational Electromechanical Converter | `TranslationalElectromechanicalConverter` | `translational_electromechanical_converter` |
| Voltage-Controlled Voltage Source | `VoltageControlledVoltageSource` | `voltage_controlled_voltage_source` |
| Voltage-Controlled Current Source | `VoltageControlledCurrentSource` | `voltage_controlled_current_source` |
| Current-Controlled Voltage Source | `CurrentControlledVoltageSource` | `current_controlled_voltage_source` |
| Current-Controlled Current Source | `CurrentControlledCurrentSource` | `current_controlled_current_source` |

남은 다섯 개 (Switch, Variable Resistor, Memristor, Mutual Inductor, Thermal Resistor)는 055b다.

## 배경: 부품 식

흐름량 q는 포트에서 부품 안으로 들어가는 쪽이 양이다 (NuriNetwork 규칙). 전압 vₖ = e(+ₖ) − e(−ₖ). 식은 Simscape R2026a Foundation 블록의 지배식과 같다 (검수 에이전트가 원본을 읽고 확인, 시험 회로로 Simscape와 비교).

1. **Floating Reference** `FloatingReference(; capacitance_F=1e-6, parasitic_conductance_S=0)`, 포트 하나 (n). 절대 기준 (e = 0)으로 흐르는 전류 i = C dv/dt + G v, v = e_n. 상태 v (처음 값 0), 내부 미지수 i 하나. `ThermalMass`처럼 `evaluate_across_store!(…, 0.0)`로 조립하고, 상태 미분 dv/dt = (i − G v)/C. Simscape C의 기본 단위는 µF다 (기본값 1 µF = 1e-6 F). Nuri는 F 단위다.
2. **Gyrator** `Gyrator(; conductance_S=1)`, 포트 (1+, 1−, 2+, 2−). i₁ = G v₂, i₂ = −G v₁. iₖ는 +ₖ로 들어가 −ₖ로 나가는 전류다. 내부 미지수 없음.
3. **Ideal Transformer** `IdealTransformer(; winding_ratio=1)`, 포트 (1+, 1−, 2+, 2−). v₁ = n v₂, i₂ = −n i₁. 내부 미지수 i₁ 하나, 식 v₁ − n v₂ = 0.
4. **Rotational Electromechanical Converter** `RotationalElectromechanicalConverter(; constant_V_s_rad=0.1)`, 포트 (+, −, R, C). v = K (ω_R − ω_C), R에서 C로 부품을 지나는 토크 τ = −K i. 내부 미지수 i 하나 (+로 들어가는 전류), 식 v − K (ω_R − ω_C) = 0, 흐름량 q_R = −K i, q_C = +K i.
5. **Translational Electromechanical Converter** `TranslationalElectromechanicalConverter(; constant_V_s_m=0.1)`, 포트 (+, −, R, C). v = K (v_R − v_C), f = −K i. 4와 같은 구조.
6. **Infinite Resistance** `InfiniteResistance()`, 포트 (+, −). 전류 0. 식과 미지수를 더하지 않는다 (`InfiniteThermalResistance`와 같다).
7. **Open Circuit** `OpenCircuit()`, 포트 하나. 전류 0. 식과 미지수를 더하지 않는다 (`PerfectInsulator`와 같다).
8. **Op-Amp** `OpAmp()`, 포트 (+, −, out). 이상 연산 증폭기: 입력 전류 0, e₊ − e₋ = 0. 출력 전류 i_out (out에서 부품 안으로 들어가 절대 기준으로 나가는 전류)은 내부 미지수다. 식 e₊ − e₋ = 0, 흐름량 q_out = i_out. + 와 − 포트에는 흐름량을 더하지 않는다.
9. 제어 원천의 포트는 (in+, in−, out+, out−)다. 전류 출력 원천 (VCCS, CCCS)의 out+는 Simscape의 head (전류가 나오는 쪽), out−는 tail이다. 출력 전류 i₂는 부품 안에서 tail → head로 흐른다: q_out+ = −i₂, q_out− = +i₂ (기존 `DCCurrentSource`와 같은 방향).
   - **VCVS** `VoltageControlledVoltageSource(; gain=1)`: i₁ = 0, v₂ = K v₁. 내부 미지수 i₂ (out+로 들어가는 전류), 식 v₂ − K v₁ = 0.
   - **VCCS** `VoltageControlledCurrentSource(; transconductance_S=1)`: i₁ = 0, i₂ = K v₁. 내부 미지수 없음.
   - **CCVS** `CurrentControlledVoltageSource(; transresistance_Ohm=1)`: v₁ = 0, v₂ = K i₁. 내부 미지수 i₁ (in+로 들어감), i₂ (out+로 들어감). 식 v₁ = 0, v₂ − K i₁ = 0.
   - **CCCS** `CurrentControlledCurrentSource(; gain=1)`: v₁ = 0, i₂ = K i₁. 내부 미지수 i₁, 식 v₁ = 0, 흐름량 q_out+ = −K i₁, q_out− = +K i₁.

모두 선형이다 (`is_linear` = true). Jacobian은 해석적으로 쓴다 (시제품과 같다).

## 구현할 것

1. 새 파일 `packages/NuriNetwork/src/electrical_reference_elements.jl` (1, 6, 7), `electrical_twoports.jl` (2, 3, 4, 5, 8), `electrical_controlled_sources.jl` (9). 주 파일에 `include`와 `export`를 더한다.
2. 각 부품의 docstring에 위 식, 포트 순서, 단위를 쓴다.
3. 검사 (`ArgumentError`): FloatingReference C > 0, G ≥ 0. Gyrator G > 0. IdealTransformer n > 0. 변환기 K와 제어 원천 이득은 유한한 수 (Simscape는 부호를 검사하지 않는다. 0과 음수도 받는다). 모든 수는 NaN이 아니고 유한하다.
4. CLI (`network_case.jl`): 위 표의 `type`. 키는 Simscape 매개변수 이름이다.

   | type | 키 → 인수 |
   |---|---|
   | `floating_reference` | `C` → capacitance_F, `G_parasitic` → parasitic_conductance_S |
   | `gyrator` | `G` → conductance_S |
   | `ideal_transformer` | `n` → winding_ratio |
   | `rotational_electromechanical_converter` | `K` → constant_V_s_rad |
   | `translational_electromechanical_converter` | `K` → constant_V_s_m |
   | `voltage_controlled_voltage_source` | `K` → gain |
   | `voltage_controlled_current_source` | `K` → transconductance_S |
   | `current_controlled_voltage_source` | `K` → transresistance_Ohm |
   | `current_controlled_current_source` | `K` → gain |
   | `infinite_resistance`, `open_circuit`, `op_amp` | 키 없음 |

5. 예제 `examples/system/dc_motor.toml`: 시험 회로 A4 (아래). 회로망 블록 이름 "net", method "bdf", rtol 1e-8, atol 1e-11, t_end 0.5, n_steps 100. 부품 이름과 순서는 A4 표와 같다.
6. `benchmarks/bench_system_speed.jl`의 예제 이름 목록 (별도 난수열을 쓰는 목록, 지금 "rack_and_pinion" … "worm_gear")에 "dc_motor"를 더한다. 기존 예제의 표본 순서를 지키려는 것이다.
7. fixture `benchmarks/electrical_twoports_fixtures.jl` (모듈 `ElectricalTwoportsFixtures`): 회로 A1~A11의 회로망과 시스템, 끝 시각, 해석해 함수, Simscape CSV와 기준해 CSV 읽기, 상대 오차.
8. 벤치마크 `benchmarks/bench_electrical_twoports.jl`, 속도 측정 `benchmarks/compare/electrical_twoports_work_precision.jl` (A1, A3, A4, A5. `magnetic_work_precision.jl`과 같은 형식과 rtol 격자 m = 4, 6, …, 48), `benchmarks/compare/alternating_timing.jl`에 측정 "electrical_twoports" (matlab_function `simscape_electrical_twoports_timing`, 쌍 dopri5/ode45, bdf/ode15s, ndf/ode15s, report_only 없음)를 더한다. 머리 주석의 측정 이름 목록에도 더한다.

## 시험 회로 (2026-12-13, 시제품 `circuits.jl`, Simscape `simscape_electrical_twoports.m`)

절점 "ground"는 e = 0이다. 커패시터는 r = 0, g = 0, 처음 전압 0. 인덕터는 r = 0, g = 0, 처음 전류 0. 출력은 회로망 블록의 출력 순서 (센서를 더한 순서)다. 기록 시각 101개 (n_steps = 100).

| 회로 | 부품 (이름: 부품, 절점) | t_end [s] | 출력 | 해석해 |
|---|---|---|---|---|
| A1 Op-Amp 손실 적분기 | Vin: DC 1 V (in, ground); R1: 1 kΩ (in, m); U: OpAmp (ground, m, o); Rf: 10 kΩ (m, o); C: 1 µF (m, o); Vo: 전압 센서 (o, ground); IL: 전류 센서 (o, l); RL: 2 kΩ (l, ground) | 30e-3 | v_o, i_L | v_c = 10 (1 − e^(−t/τ)), τ = 10 ms; v_o = −v_c, i_L = v_o/2000 |
| A2 Gyrator | Vs: DC 1 V (s, ground); R: 100 Ω (s, a); I1: 전류 센서 (a, b); Gy: G 0.01 S (b, ground, c, ground); C: 1 µF (c, ground); V2: 전압 센서 (c, ground) | 5e-4 | i₁, v₂ | 1차 쪽 인덕턴스 C/G² = 0.01 H, τ = 1e-4 s; i₁ = 0.01 (1 − e^(−t/τ)), v₂ = i₁/G |
| A3 Ideal Transformer | Vs: DC 10 V (s, ground); R1: 10 Ω (s, a); I1: 전류 센서 (a, b); T: n 2 (b, ground, c, ground); I2: 전류 센서 (c, d); R2: 100 Ω (d, e); C: 10 µF (e, ground); VC: 전압 센서 (e, ground) | 7e-3 | i₁, 2차 부하 전류, v_C | 1차로 옮긴 회로 R = 10 + n² 100 = 410 Ω, C = 10 µF/n² = 2.5 µF, τ = 1.025 ms; i₁ = (10/410) e^(−t/τ), 부하 전류 = n i₁, v_C = 10 (1 − e^(−t/τ))/n |
| A4 DC 전동기 | Vs: DC 12 V (s, ground); R: 2 Ω (s, a); L: 0.01 H (a, b); I: 전류 센서 (b, c); M: 회전 변환기 K 0.05 (c, ground, w, ground); J: Inertia 1e-3 kg·m², 처음 0 (w); B: Rotational Damper 1e-4 N·m·s/rad (w, ground); S: RotationalMotionSensor (w, ground) | 0.5 | i, ω, θ | [i, ω, θ]′ = A [i, ω, θ] + f, A = [−R/L −K/L 0; K/J −b/J 0; 0 1 0], f = [V/L, 0, 0], 처음 0. 확대 행렬의 지수 exp([A f; 0 0] t)의 마지막 열로 계산한다 |
| A5 음성 코일 | Vs: DC 5 V (s, ground); R: 4 Ω (s, a); I: 전류 센서 (a, b); M: 직선 변환기 K 2 (b, ground, x, ground); m: Mass 0.05 kg, 처음 0 (x); k: Translational Spring 400 N/m, 처음 변형 0 (x, ground); c: Translational Damper 0.5 N·s/m (x, ground); S: TranslationalMotionSensor (x, ground) | 0.5 | i, v, x | [x, v]′ = [0 1; −k/m −(c + K²/R)/m] [x, v] + [0, K V/(R m)], i = (V − K v)/R |
| A6 VCVS | 입력 RC (Vs: DC 1 V (s, ground); R: 1 kΩ (s, a); C: 1 µF (a, ground)); E: K 5 (a, ground, o, ground); I: 전류 센서 (o, l); RL: 500 Ω (l, ground) | 5e-3 | i | v_C = 1 − e^(−t/1 ms); i = 5 v_C/500 |
| A7 VCCS | 입력 RC; G: K 1e-3 S (a, ground, o, ground); I: 전류 센서 (o, l); C2: 2 µF (l, ground); V: 전압 센서 (l, ground) | 5e-3 | i, v | i = 1e-3 v_C; v = 1e-3 (t − τ (1 − e^(−t/τ)))/2e-6, τ = 1 ms |
| A8 CCVS | Vs: DC 1 V (s, ground); R: 1 kΩ (s, a); H: K 100 Ω (a, b, o, ground); C: 1 µF (b, ground); RL: 500 Ω (o, ground); V: 전압 센서 (o, ground) | 5e-3 | v | i₁ = 1e-3 e^(−t/τ); v = 100 i₁ |
| A9 CCCS | A8과 같고 H 대신 F: K 3 (a, b, o, ground) | 5e-3 | v | v = 3 i₁ · 500 |
| A10 Floating Reference | Is: DC 1 mA (a, b); FA: C 1 µF, G 1e-3 S (a); FB: 같음 (b); IR: 전류 센서 (a, r); R: 2 kΩ (r, b); V: 전압 센서 (a, b). "ground" 절점 없음 | 2.5e-3 | i_R, v_ab | d = v_ab: C d′ = 2 I − (G + 2/R) d, d(0) = 0; i_R = d/R |
| A11 Infinite Resistance, Open Circuit | 입력 RC에 Rinf: InfiniteResistance (s, a), Open: OpenCircuit (a), V: 전압 센서 (a, ground)를 더함 | 5e-3 | v_C | 1 − e^(−t/1 ms) |

Simscape 쪽은 같은 회로다 (포트 배치는 `simscape_electrical_twoports.m` 머리 주석). 커패시터 전압, 인덕터 전류, 관성·질량 속도, 스프링 변형의 처음 값을 우선순위 High로 0에 둔다. A10에는 Electrical Reference가 없다.

## 단위 테스트 (`packages/NuriNetwork/test/electrical_twoports.jl`, `runtests.jl`에 더한다)

1. 검사 오류: FloatingReference C 0, G −1; Gyrator G 0; IdealTransformer n 0, n −2; 변환기 K NaN, Inf; VCVS gain NaN; CCCS gain Inf. 오류가 아닌 것: 모든 기본값, 변환기 K −0.1, 제어 원천 이득 0과 −2.
2. 구조: `component_internals`, `component_states`, `port_domains`가 "배경"과 같다 (FloatingReference 1, 1, (Electrical,); Gyrator 0, 0; IdealTransformer 1, 0; 변환기 1, 0, (Electrical, Electrical, MechanicalRotational 또는 MechanicalTranslational ×2); InfiniteResistance 0, 0; OpenCircuit 0, 0, (Electrical,); OpAmp 1, 0, (Electrical ×3); VCVS 1; VCCS 0; CCVS 2; CCCS 1). 모두 `is_linear`.
3. Jacobian: 부품마다 무작위 점 (난수열 `MersenneTwister(55)`, 위치량과 내부 미지수 각 [−2, 2])에서 해석적 Jacobian이 중앙 차분 (간격 1e-6)과 1e-8 · max(1, |원소|) 안이다. 변환기와 제어 원천은 이득 0.37과 −1.3 두 값.
4. 해석해: A1~A11 × DOPRI5, BDF, NDF (rtol 1e-10, atol 1e-13)의 상대 오차 ≤ 아래 B1의 rtol 1e-10 한계.
5. 희소·조밀: A1~A11을 `linear_solver=:sparse`와 `:dense`로 풀면 (BDF rtol 1e-10) 출력 차이 ≤ 1e-10 · max(1, 최대 크기). 시제품 최대 6.4e-12 (A3).
6. 손실 없음: Gyrator, IdealTransformer, 두 변환기 (이득 0.37과 −1.3)의 `evaluate!`를 무작위 점 (`MersenneTwister(56)`)에서 부르고, 포트 흐름량 잔차 q와 위치량 e로 부품이 받는 전력 Σ eₖ qₖ를 계산하면 |Σ| ≤ 1e-12 · Σ |eₖ qₖ|다. 두 단자쌍 결합 (Transformer, 변환기)은 식이 성립하는 점을 쓴다: e₂, e₃, e₄, i₁을 무작위로 두고 e₁ = e₂ + K (e₃ − e₄).
7. 할당: 12개 부품의 `evaluate!`, FloatingReference의 `state_derivatives!`가 한 번 부른 뒤 `@allocated == 0`이다 (051 테스트 12와 같은 방식).
8. CLI: `examples/system/dc_motor.toml`이 fixture A4 (BDF rtol 1e-8, atol 1e-11)와 `==`. 위 키 표의 키마다 API 부품과 같은 결과 (A1, A2, A3, A5, A6~A10을 사례 글로 만들어 BDF rtol 1e-8로 비교). 오류: `gyrator`의 `G = 0`, `floating_reference`의 `C = -1`.

## 기존 테스트 변경

없음. 새 예제 "dc_motor"는 예제 디렉터리를 도는 기존 테스트 세 개 (`packages/NuriNetwork/test/sparse_network.jl`의 예제 경로 비교, `packages/NuriSystem/test/system_speed.jl`의 "희소와 밀집 BDF 끝 값", `benchmarks/bench_system_speed.jl`의 예제 구조)에 들어간다. 셋 다 통과해야 한다. 통과하지 않으면 고치지 말고 보고서의 "질문"에 적는다 (문제 기록 026 1.7에 비슷한 사례가 있다).

## 벤치마크 (`benchmarks/bench_electrical_twoports.jl`)

줄 `ELECTRICAL_TWOPORTS <회로> <방법> rtol=<값> reference=<상대 오차> simscape=<상대 차이>`. simscape 칸은 rtol 1e-10 줄에만 쓰고, 다른 줄은 `-`.

상대 오차는 출력 열마다 max |차이| / max |기준해|의 최대다 (기준해 열의 크기로 나눈다. 시제품 `relative_error`와 같다).

| 검사 | 판정 |
|---|---|
| B1 해석해 | 11개 회로 × DOPRI5, BDF, NDF × rtol 1e-6, 1e-8, 1e-10 (atol 1e-3 rtol). 상대 오차 ≤ 아래 표 |
| B2 Simscape | rtol 1e-10 결과와 `simscape_electrical_twoports_<회로>.csv`의 상대 차이 (Simscape 열 크기로 나눔) ≤ 아래 표 |

B1 한계 (시제품 측정의 3배를 유효 숫자 1개로 올림. 칸마다 rtol 1e-6, 1e-8, 1e-10):

| 회로 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| A1, A2, A3, A6~A11 | 5e-7, 6e-9, 6e-11 | 4e-6, 9e-8, 3e-9 | 5e-6, 1e-7, 3e-9 |
| A4 | 7e-6, 6e-8, 3e-10 | 3e-6, 8e-8, 2e-9 | 3e-6, 8e-8, 2e-9 |
| A5 | 2e-6, 2e-8, 2e-10 | 3e-5, 6e-7, 2e-8 | 3e-5, 6e-7, 2e-8 |

시제품 측정 (`measure.jl`):

| 회로 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| A1 | 9.44e-08, 1.15e-09, 1.22e-11 | 1.10e-06, 2.87e-08, 7.26e-10 | 1.41e-06, 3.01e-08, 7.27e-10 |
| A2 | 1.14e-07, 1.31e-09, 1.40e-11 | 1.11e-06, 2.89e-08, 6.97e-10 | 1.12e-06, 2.85e-08, 6.98e-10 |
| A3 | 1.15e-07, 1.33e-09, 1.43e-11 | 1.09e-06, 2.85e-08, 6.92e-10 | 1.13e-06, 2.84e-08, 6.92e-10 |
| A4 | 2.25e-06, 1.81e-08, 9.19e-11 | 9.06e-07, 2.58e-08, 6.38e-10 | 9.83e-07, 2.58e-08, 6.37e-10 |
| A5 | 5.78e-07, 5.79e-09, 5.89e-11 | 7.03e-06, 1.69e-07, 3.98e-09 | 6.83e-06, 1.68e-07, 3.90e-09 |
| A6 | 1.14e-07, 1.31e-09, 1.40e-11 | 1.11e-06, 2.89e-08, 6.97e-10 | 1.12e-06, 2.85e-08, 6.98e-10 |
| A7 | 1.41e-07, 1.72e-09, 1.84e-11 | 1.06e-06, 2.74e-08, 6.66e-10 | 1.05e-06, 2.74e-08, 6.67e-10 |
| A8 | 1.13e-07, 1.31e-09, 1.39e-11 | 1.10e-06, 2.87e-08, 6.92e-10 | 1.11e-06, 2.83e-08, 6.94e-10 |
| A9 | 1.13e-07, 1.31e-09, 1.39e-11 | 1.10e-06, 2.87e-08, 6.92e-10 | 1.11e-06, 2.83e-08, 6.94e-10 |
| A10 | 1.14e-07, 1.31e-09, 1.40e-11 | 1.11e-06, 2.87e-08, 6.96e-10 | 1.12e-06, 2.84e-08, 6.98e-10 |
| A11 | 1.14e-07, 1.31e-09, 1.40e-11 | 1.11e-06, 2.89e-08, 6.97e-10 | 1.12e-06, 2.85e-08, 6.98e-10 |

B2 한계 (rtol 1e-10 세 방법의 최대 × 3, 유효 숫자 1개로 올림. 모든 방법에 같은 한계):

| 회로 | 한계 | 측정 (DOPRI5, BDF, NDF) |
|---|---|---|
| A1 | 3e-9 | 6.64e-11, 7.28e-10, 7.29e-10 |
| A2 | 2e-9 | 1.38e-10, 5.89e-10, 5.90e-10 |
| A3 | 4e-9 | 4.87e-10, 1.16e-9, 1.16e-9 |
| A4 | 2e-9 | 5.46e-10, 2.70e-10, 2.73e-10 |
| A5 | 3e-8 | 7.79e-9, 5.39e-9, 5.44e-9 |
| A6 | 3e-9 | 8.26e-11, 7.65e-10, 7.67e-10 |
| A7 | 3e-9 | 1.46e-10, 7.82e-10, 7.81e-10 |
| A8 | 3e-9 | 8.21e-11, 7.60e-10, 7.61e-10 |
| A9 | 3e-9 | 8.21e-11, 7.60e-10, 7.61e-10 |
| A10 | 2e-7 | 4.71e-8 (세 방법) |
| A11 | 3e-9 | 8.26e-11, 7.65e-10, 7.67e-10 |

A10의 B2가 큰 것은 Simscape 쪽 오차다: Simscape 결과와 해석해의 차이가 4.71e-8이고, Nuri와 해석해의 차이는 7e-10 이하다.

## 속도 (보고만, 2026-12-13 사용자 결정)

검수 에이전트가 `alternating_timing.jl electrical_twoports`로 잰다. Simscape보다 느린 점이 있어도 병합을 막지 않고 ROADMAP 개선 목록에 적는다 (2026-12-13 사용자 결정 "느린 것에 집착하지 말자, 전부 만들고 나서 하나씩 개선"). Simscape 측정은 검수 에이전트가 이미 돌렸다 (`benchmarks/data/simscape_electrical_twoports_timing.csv`, 120줄, 실패 0).

## 허용 의존성

새 의존성 없음.

## 합격 기준

1. 단위 테스트 1~8, 벤치마크 B1, B2 통과.
2. 기존 벤치마크 줄과 기존 CLI 예제 출력 불변 (새 예제의 구조 줄 하나는 예외. 실행 시간 값은 문자 비교에서 뺀다).
3. 루트 `Pkg.test()` 통과.
4. `electrical_twoports_work_precision.jl`이 CSV를 쓴다 (4 회로 × 3 방법 × 23 rtol = 276줄 + 머리줄 1 = 277줄).

## 범위 밖

- Switch, Variable Resistor, Memristor, Mutual Inductor, Thermal Resistor: 055b.
- 옵션 (ROADMAP 옵션 목록): Variable Resistor의 열 포트 (`thermalEnable`), Mutual Inductor의 완전 결합 (`perfectCoupling`).
- 블록의 열 손실 출력 (`powerExternalThermal`) 같은 기록 변수.
- 연산 증폭기의 이득·입력 저항이 유한한 모델 (Simscape Electrical, 추가 패키지).

## 결정 이유

| 결정 | 이유 | 근거 |
|---|---|---|
| 12개와 5개로 나눔 | 12개는 선형 정적 식이라 같은 조립 도우미로 만든다. 5개는 모드 (Switch, Variable Resistor 최솟값), 비선형 (Memristor, Thermal Resistor), 2×2 상태 결합 (Mutual Inductor)이 필요하다 | 2026-12-13 사용자 결정 "커지기 전에 나눔" (block-first) |
| 상대 오차를 기준해 열 크기로 나눔 | 회로 전류가 mA 크기라 max(1, 크기)로 나누면 한계가 너무 느슨하다 | A1 부하 전류 최대 5 mA |
| 해석해 기준 | 모든 회로가 선형 상수 계수라 닫힌 해가 있다. 손실 없는 두 단자쌍의 부호 오류를 Simscape와 독립으로 잡는다 | 시제품: 첫 A3 해석해의 변압비 방향 오류를 Simscape와 Nuri가 함께 잡음 |
| A10에 기준 절점을 두지 않음 | Floating Reference는 Electrical Reference 없이 회로의 기준을 정하는 블록이다 | Simscape A10도 Electrical Reference 없이 풀림 |
| 제어 원천 포트 순서 (in+, in−, out+, out−), 전류 출력의 out+ = head | 기존 `DCCurrentSource`의 "+ 포트로 공급" 방향과 같다 | Simscape A7, A9와 7.8e-10 |
| 변환기·제어 원천 이득의 부호를 검사하지 않음 | Simscape가 검사하지 않는다 | Foundation 원본의 assert 목록 |
| 속도는 보고만 | 2026-12-13 사용자 결정 | ROADMAP 개선 목록 |
