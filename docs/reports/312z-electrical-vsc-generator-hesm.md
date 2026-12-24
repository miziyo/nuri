# 312z 보고서

식 출처는 PC Simscape 측정 `docs/problems/312z-pc-probe.md` 1~3절과 기록 `benchmarks/data/simscape_lib_electrical_312z_*.csv`다.
블록 원본은 열지 않았다.

## 구현한 것

### 1. Average-Value Voltage Source Converter (단상)

- `packages/NuriNetwork/src/lib_electrical/average_value_vsc_single_phase.jl`: `AverageValueVoltageSourceConverter`.
  포트 (a, b, +, −). 변조파 입력 (`input=:modulation`, v_a − v_b = m V_dc)과 크기·각 입력
  (`input=:magnitude_angle`, v_a − v_b = √2 V_t sin(ωt + φ)). 직류 전류는 t < Time0이면 I_dc0, 그 뒤에는 한 주기 이동 평균
  i_dc = −(1/V_dc)(1/T)∫[t−T, t](v_a − v_b) i_a dτ다. 상태는 적분 Y = ∫₀ᵗ (v_a − v_b) i_a dτ 하나이고, 지난 값 Y(t − T)는
  Dynamic Load 단상처럼 모드 기록에 한 주기 128번 남긴 표본 (Y, dY/dt)의 3차 Hermite 보간이다.
- `case_registry_312z.jl`: `"average_value_voltage_source_converter"` 등록.
- `benchmarks/lib_electrical/single_phase_vsc_fixtures.jl`, `bench_single_phase_vsc.jl`: 기록 3사례 (av_single, av_single_step,
  av_single_angle).
- `packages/NuriNetwork/test/lib_electrical/average_value_vsc_single_phase.jl`: 매개변수, 야코비안 = 차분, 전하 보존, 기록 2사례,
  케이스 파일 키.

### 2. Simplified Generator

- `packages/NuriNetwork/src/lib_electrical/simplified_generator.jl`: `SimplifiedGenerator`. 포트 (R, C, a, b, c, n), 입력 P_ref [pu].
  크기가 일정한 내부 전압 e_k = √(2/3) V_LL cos(θ − (k − 1)2π/3), 상마다 직렬 RL (X/R 방식 또는 R, L 직접), 전력 측정 필터 T_m,
  드룹 δ, 위상 dθ/dt = ω₀(1 + δ), 축 관성 J dω/dt = τ − T_e − Dω, T_e = P_f/(η(ω + 0.01)), p_m = τω/S.
  상태 (i_a, i_b, i_c, P_f, δ, θ, ω). `instrumented=true`이면 e_k, ω, τ, T_e, P_f, p_m, δ, θ를 출력한다.
- `case_registry_312z.jl`: `"simplified_generator"` 등록.
- `benchmarks/lib_electrical/simplified_generator_fixtures.jl`, `bench_simplified_generator.jl`: 기록 4사례.
- `packages/NuriNetwork/test/lib_electrical/simplified_generator.jl`: 매개변수 (X/R → R, L), 야코비안 = 차분, 상태 미분식,
  기록 2사례, 케이스 파일 키.

### 3. Hybrid Excitation PMSM

- `packages/NuriNetwork/src/lib_electrical/hybrid_excitation_pmsm.jl`: `HybridExcitationPMSM`. 포트 (a, b, c, n, f+, f−, R, C).
  PMSM의 dq0 식에 계자 권선을 더했다 (L_mf di_f/dt가 d축 식에, (3/2) L_mf di_d/dt가 계자 식에 들어간다). d축과 계자 식은
  2×2 연립으로 푼다. abc ↔ dq0 변환과 회전자 포트 (`ee_stamp_rotor!`)는 PMSM (`synchronous_machines_pm.jl`)과 같은 틀이다.
  상태 (i_d, i_q, i_0, i_f, ω, θ_r). 시작 전류 키워드 (i_d, i_q, i_0, i_f). `instrumented=true`이면 i_d, i_q, i_0, i_f, T_e, θ_r, ω를
  출력한다.
- `case_registry_312z.jl`: `"hybrid_excitation_pmsm"` 등록.
- `benchmarks/lib_electrical/hybrid_excitation_pmsm_fixtures.jl`, `bench_hybrid_excitation_pmsm.jl`: 기록 3사례.
- `packages/NuriNetwork/test/lib_electrical/hybrid_excitation_pmsm.jl`: 매개변수, 야코비안 = 차분, dq0 식 (상태 미분을 식에 넣어
  전압이 되는지), 기록 2사례, 케이스 파일 키.

### 4. Average-Value Voltage Source Converter (Three-Phase) 확장 (두 번째 우선순위)

- `packages/NuriNetwork/src/lib_electrical/average_value_vsc.jl` (기존 `AverageValueVoltageSourceConverterThreePhase`):
  - 크기·각 입력 `input=:magnitude_angle` (입력 V_t [V 선간 실효값], φ [rad]): v_k − v_0 = √(2/3) V_t sin(ωt + φ − (k − 1)2π/3),
    `rated_frequency_Hz` (기본 60). I_dc = (P_loss − Σ e_k j_k)/V_dc. 크기·각 방식의 전압 식 시간 미분 (`time_derivative!`).
  - 손실 표 `losses=:table` (`loss_table_W`, `loss_table_currents_A`, `nominal_dc_voltage_V`): 표의 모든 점에 최소제곱 2차식
    c₀ + c₁I + c₂I²를 맞추고 (`average_vsc_loss_fit`, 정규 방정식), P_loss = c₀ + c₁(V_dc/V_nom)I + c₂I²로 쓴다. c₀ ≤ 0,
    c₁ < 0이면 오류. 기본 표는 PC 측정 스크립트의 표다 (Simscape 기본 표는 측정 문서에 없다).
  - 기존 키워드의 기본 동작은 그대로다 (`input=:modulation`, `losses=:fixed`). 기존 311x 시험·bench 통과.
- `case_registry_311x.jl`: 같은 type에 새 키 5개 (`input`, `rated_frequency_Hz`, `loss_table_W`, `loss_table_currents_A`,
  `nominal_dc_voltage_V`)를 더했다. 이미 등록된 type은 다시 등록할 수 없어 312z 파일이 아니라 이 파일을 고쳤다.
- `benchmarks/lib_electrical/three_phase_vsc_312z_fixtures.jl`, `bench_three_phase_vsc_312z.jl`: 기록 5사례 (av_three,
  av_three_angle, av_three_loss, av_three_profile, av_three_step).
- `packages/NuriNetwork/test/lib_electrical/average_value_vsc_312z.jl`: 손실 표 맞춤과 오류, 야코비안 = 차분 (표 방식, 크기·각 +
  계수 방식), 크기·각 전압 식, 기록 2사례, 케이스 파일 키.
- 펄스 막힘 (허용 입력, 이상 정류기 도통·끊김)은 하지 않았다 (질문·남은 일 참고).

## 테스트 결과

### 1. 단상 변환기

`julia --project=. benchmarks/lib_electrical/bench_single_phase_vsc.jl` (BDF rtol 1e-8). 값은 열마다 (최대 차이)/(기록 최대 크기)다.
기록 t = 0 점 (Simscape 시작 풀이 값)과 값이 뛰는 시각 (변조파 계단 0.04 s, 평균 시작 Time0)의 점은 뺀다 (Simscape 기록은
그 시각에 뛴 뒤의 값을 적는다).

| 사례 | v_a | i_ac | V_dc | i_dc | 판정 한계 |
|---|---|---|---|---|---|
| av_single (로컬 풀이기) | 1.6e-6 | 9.6e-4 | 1.7e-6 | 3.7e-4 | 2e-2 |
| av_single_step (로컬 풀이기) | 1.2e-5 | 8.2e-3 | 1.2e-5 | 1.2e-3 | 2e-2 |
| av_single_angle (가변 간격) | 3.5e-12 | 3.1e-6 | 7.5e-9 | 5.0e-6 | 2e-5 |

판정 한계의 근거: av_single, av_single_step 기록은 Simscape 로컬 풀이기 (후진 오일러, 10 µs)로 풀었다. PC가 간격을 20 µs로
늘려 다시 풀었더니 파형이 1.7 %, 1.8 % 바뀌었다 (측정 문서 9절). 1차 방법이라 10 µs 기록 자체의 오차도 같은 크기다.
그래서 한계를 2e-2로 두었다. av_single_step의 i_ac 8.2e-3은 계단 직후 (0.0401 s)의 0.33 A다. 후진 오일러가 L/R = 2 ms
과도를 10 µs로 푼 오차의 크기와 맞다. 가변 간격 기록 (허용 오차 1e-6)은 2e-5로 판정한다.

단위 시험: `julia --project=. /tmp/one_312z.jl packages/NuriNetwork/test/lib_electrical/average_value_vsc_single_phase.jl`
34개 통과.

### 2. Simplified Generator

`julia --project=. benchmarks/lib_electrical/bench_simplified_generator.jl` (BDF rtol 1e-8). 열 16개 (상전압, 상전류, 내부 전압,
축 속도, 축 토크, T_e, P_f, p_m, δ, θ)를 모두 비교한다. 값은 열마다 (최대 차이)/(기록 최대 크기)이고 θ만 절대 차이 [rad]다.
기록 t = 0 점과 스위치 시각 (0.1 s)의 점은 뺀다.

| 사례 | 축 토크·p_m 밖의 최대 | 축 토크·p_m | 판정 한계 |
|---|---|---|---|
| gn_no_load | 1.1e-7 | 3.0e-5 | 1e-5 / 5e-5 |
| gn_load | 7.6e-7 | 7.3e-6 | 1e-5 / 5e-5 |
| gn_short | 1.9e-6 | 2.0e-6 | 1e-5 / 5e-5 |
| gn_shaft | 2.0e-7 | 8.7e-9 (p_m) | 1e-5 / 5e-5 |

- 기록은 가변 간격 (허용 오차 1e-7)이다. 판정 한계 1e-5는 그 위의 여유다.
- 축을 이상 각속도 원천에 바로 달면 축 속도 상태가 입력에 묶인 종속 상태가 되어 Nuri 회로망이 풀지 못한다
  ("dependent states driven by inputs are not supported"). 그래서 시험 회로에서 원천과 축을 아주 단단한 감쇠기
  (1e8 N·m·s/rad)로 이었다. 이때 τ = T_e + J dω/dt이고, 남는 J dω/dt (시정수 J/B = 1e-8 s)가 무부하 사례 축 토크의 상대
  3e-5다 (T_e 자체가 0.13 N·m로 작다). 이것은 시험 회로의 차이이므로 축 토크와 p_m만 5e-5로 판정한다. 감쇠기를 1e9로
  올리면 이 차이는 줄지만 속도 상태의 절대 허용 오차가 B배로 토크에 들어가 무부하 사례가 2e-4로 나빠졌다.
- θ 시작값: Simscape는 시작 풀이에서 θ를 정한다 (기록 t = 0의 θ가 gn_no_load −π/6, gn_load π/6, gn_shaft 0). 시작값 키워드
  `initial_angle_rad`에 기록 t = 0 값을 준다.

### 3. Hybrid Excitation PMSM

`julia --project=. benchmarks/lib_electrical/bench_hybrid_excitation_pmsm.jl` (BDF rtol 1e-8). 열 10개 (i_a, i_b, i_c, i_d, i_q,
i_0, i_f, T_e, 각, 속도). 값은 열마다 (최대 차이)/(기록 최대 크기, 1 이상)이다. 기록은 가변 간격 (허용 오차 1e-8)이다.

| 사례 | 최대 | 판정 한계 |
|---|---|---|
| hm_voltage | 1.5e-7 | 1e-6 |
| hm_field | 1.5e-7 | 1e-6 |
| hm_free | 1.2e-7 | 1e-6 |

- 축을 20 rad/s로 돌리는 두 사례는 발전기와 같은 이유로 각속도 원천과 축을 1e8 N·m·s/rad 감쇠기로 이었다.
- hm_free: Simscape 시작 풀이가 i_f(0) = 3.507 A, i_d(0) = −7.6e-4 A로 정했다. 시작 전류 키워드
  (`initial_field_current_A`, `initial_d_current_A`)에 기록 t = 0 값을 준다.

### 4. 3상 변환기 확장

`julia --project=. benchmarks/lib_electrical/bench_three_phase_vsc_312z.jl` (BDF rtol 1e-8). 기록은 가변 간격 (허용 오차 1e-7)이다.
상전압은 세 상 평균을 뺀 값으로 비교한다 (변환기 중성점이 떠 있고 누설 값이 달라 공통 전압이 다르다, 측정 문서 9절과 같은
비교). 손실은 기록의 V_dc와 상 전류를 Nuri 손실 식에 넣어 기록 손실과 비교한다.

| 사례 | 상 전류·I_dc | 상전압 (평균 제외)·V_dc·손실 | 판정 한계 |
|---|---|---|---|
| av_three | 6.4e-6 | 6.0e-9 | 2e-5 / 1e-6 |
| av_three_angle | 6.4e-6 | 3.0e-9 | 2e-5 / 1e-6 |
| av_three_loss | 6.4e-6 | 6.3e-9 (손실 4.6e-12) | 2e-5 / 1e-6 |
| av_three_profile | 6.5e-6 | 1.0e-8 (손실 1.0e-8) | 2e-5 / 1e-6 |
| av_three_step | 3.8e-6 | 6.3e-9 | 2e-5 / 1e-6 |

상 전류의 6e-6은 변환기 중성점 누설의 차이 (Simscape 1e-6 S, Nuri 기본 1e-5 S)다. 1e-6 S로 돌리면 회로망 Newton이
수렴하지 않는다 (av_three에서 t = 9.45 ms, 311x에서 적어 둔 문제와 같다). 그래서 상 전류와 I_dc는 2e-5로 판정한다.

### 단위 시험과 정리 규칙

- 단위 시험 (각각 `julia --project=. /tmp/one_312z.jl <시험 파일>`): `average_value_vsc_single_phase.jl` 34개,
  `simplified_generator.jl` 61개, `hybrid_excitation_pmsm.jl` 49개, `average_value_vsc_312z.jl` 50개, 기존 `average_value_vsc.jl`
  11개 모두 통과.
- 정리 규칙 `julia --project=. -e 'using Test; const ROOT = pwd(); include("test/cleanup.jl")'` 통과.
- 기존 `bench_average_value_vsc.jl` 통과.

## 명세와 다른 점

- 단상 변환기 변조파 방식의 b 단자: Simscape는 a로 나간 전류가 b로 돌아오지 않는다 (b를 10 kOhm으로 접지하면 b가 300 kV까지
  오른다, 측정 문서 1절). Nuri는 두 방식 모두 a로 들어간 전류가 b로 나오는 물리 모델이다 (전하 보존). Simscape와는 b를 직접
  접지한 사례 (av_single, av_single_step)만 비교한다. 크기·각 방식은 Simscape도 b로 전류가 돌아오므로 b를 10 kOhm으로 접지한
  기록 (av_single_angle)과 그대로 비교한다.
- 단상 변환기에서 V_dc ≤ 0이면 평균 구간의 i_dc를 0으로 둔다 (0으로 나누기를 피한다). Simscape의 이 경우 동작은 재지 않았다.
- 단상 변환기의 변조파는 자르지 않는다 (3상 블록은 ±1로 자른다). 단상의 자르기는 기록에 없어 확인하지 못했다.

- Simplified Generator의 θ 시작값은 Simscape처럼 시작 풀이로 정하지 않고 키워드 (`initial_angle_rad`, 기본 0)로 준다.
- Simplified Generator의 직렬 RL 방식 (`impedance=:series_rl`)은 측정하지 않은 방식이다 (측정 문서 8절). 식은 X/R 방식과
  같은 R, L 자리에 값을 그대로 넣는 것으로 두었다.

- Hybrid Excitation PMSM의 전류 시작값은 Simscape처럼 시작 풀이로 정하지 않고 키워드 (기본 0)로 준다.
- Hybrid Excitation PMSM은 영상분을 늘 포함한다 (중성점 포트가 있다). 표 방식, L_s·L_m·M_s 방식, 회전자 감쇠, 철손, 열 포트는
  없다 (측정 문서 8절에서도 재지 않았다).

- 3상 변환기 손실 표의 기본 표는 PC 측정 스크립트의 표다 (Simscape 기본 표를 모른다).
- 3상 변환기의 펄스 막힘은 없다 (아래 남은 일).

### 남은 일

- 3상 변환기 펄스 막힘 (허용 입력, 기록 av_blocked, av_rectifier). 설계 생각: 허용 입력과 내부 미지수 g를 더하고, 모드
  (동작, 정류 도통, 정류 끊김)를 둔다. 도통: j_k = g (v_k − v_0), Σ(v_k − v_0)² = (V_dc π/(3√2))², 손실 k_rec I².
  끊김: i = 0. 어려운 점: (1) 끊김에서 i = 0을 그대로 쓰면 교류 쪽 직렬 인덕터 전류가 0에 묶인 종속 상태가 되어 모드마다
  상태 제약이 바뀐다 (작은 누설 컨덕턴스로 피할 수 있으나 Simscape와 다르다). (2) 도통에서 g → 0이면 전압 방향이 정해지지
  않아 야코비안이 특이해진다. (3) 끊긴 순간 U = V_dc π/(3√2)라 도통 문턱 감시 함수가 0에서 시작한다
  (`crosses_from_rest`가 필요하고, Simscape도 av_rectifier에서 1000번 넘게 도통·끊김을 오갔다). 시간이 모자라 하지 않았다.
- 3상 변환기 열 포트, 3상 합성 포트. 발전기 기생 컨덕턴스·떠 있는 중성점. HESM 표 방식 (측정 문서 8절에서 재지 않음).

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| av_single_step의 v_a가 0.04 s 한 점에서 358 V 다름 | Simscape 기록은 계단 시각에 뛴 뒤의 값을 적는다 | 값이 뛰는 시각의 점을 비교에서 뺀다 | 해결 |
| 3상 변환기 중성점 누설을 Simscape 값 (1e-6 S)으로 두면 수렴하지 않음 | 311x에서 적은 반올림 문제와 같다 | Nuri 기본 1e-5 S로 비교하고 상 전류 한계를 2e-5로 둔다 | 받아들임 |
| 발전기 축을 각속도 원천에 달면 회로망이 오류로 멈춤 | 축 속도 상태가 입력에 묶인 종속 상태가 된다 (Nuri 회로망이 지원하지 않음) | 시험 회로에서 1e8 N·m·s/rad 감쇠기로 잇는다 | 우회 |

## 질문

없음
