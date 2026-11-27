# 021 — 선형 기구와 기어, 기계 속도 비교

먼저 `AGENTS.md`, `ROADMAP.md`의 "2단계 작업" 표, `docs/simscape-coverage.md`(묶음 2), `docs/surveys/bundle2-mechanical-magnetic-thermal.md`(1f 기어), `docs/tasks/017b-electrical-network.md`(부품 인터페이스), `docs/tasks/019-dependent-states.md`(종속 상태), `docs/tasks/020-mechanical-components.md`(기계 부품)를 읽는다. 참고: `benchmarks/matlab/simscape_mechanisms.m`(Simscape 모델), `prototypes/021-mechanisms/analytic_check.jl`(닫힌 해), `prototypes/021-mechanisms/mechanisms_prototype.jl`(부품 인터페이스로 짧게 만든 기구와 B1 측정. 짧게 쓰려고 두 포트 기구를 결합기 하나로 썼다. 패키지는 아래 표처럼 부품마다 따로 정의한다), `benchmarks/compare/electrical_work_precision.jl`(속도 측정 스크립트의 본보기). 동작은 이 명세의 글을 따른다. 이 명세에 쓰지 않은 017b~020의 규칙은 그대로 둔다.

## 목표

1. Simscape Foundation의 선형 기구 블록(Gear Box, Lever, Wheel and Axle)과 Driveline의 이상 기어 블록(Simple Gear, Rack & Pinion)을 회로망 부품으로 더한다.
2. 기계 모델의 같은 정확도 속도를 Simscape와 비교하는 측정 스크립트를 만든다 (작업 020에서 미룬 것).

## 배경

### 식

기구 부품의 포트는 모두 기준(ground)에 대한 한 포트다 (Simscape `t_in : S.t -> *`). 흐름량 q는 그 포트의 절점에서 부품 안으로 들어가는 값이다. 내부 미지수는 q 하나다. 식은 Simscape 소스(`+foundation/+mechanical/+mechanisms`, MATLAB R2026a)와 같다. Driveline 두 블록은 소스가 암호화되어 있어서 공개 문서의 식에 Simscape를 블랙박스로 돌린 결과로 부호를 정했다 (아래 "부호 확인").

| 부품 | 포트 (분야) | 식 | Simscape 기본값 |
|---|---|---|---|
| `GearBox` | S, O (회전, 회전) | e_S = ratio · e_O, q_O = −ratio · q_S | ratio = 5 |
| `Lever` | A, B, C (직선 3개) | e_C = a e_A + b e_B, q_A = −a q_C, q_B = −b q_C. a = arm_BC/(arm_AC + arm_BC), b = arm_AC/(arm_AC + arm_BC) | arm_AC = arm_BC = 0.1 m |
| `WheelAndAxle` | A (회전), P (직선) | e_P = o R e_A, q_A = −o R q_P. o = +1 (positive), −1 (negative) | R = 0.05 m, positive |
| `SimpleGear` | B, F (회전, 회전) | e_B = s g e_F. B 흐름량 = q + μ_B e_B, F 흐름량 = −s g q + μ_F e_F. s = −1 (opposite), +1 (same) | g = 2, opposite, μ = [0, 0] |
| `RackAndPinion` | P (회전), R (직선) | e_R = β r e_P. R 흐름량 = q + μ_R e_R, P 흐름량 = −β r q + μ_P e_P. β = +1 (positive), −1 (negative). r = radius 또는 n_teeth · x_tooth / (2π) | radius = 0.1 m, n_teeth = 20, x_tooth = 0.005 m, positive, μ_P = μ_R = 0 |

- 위 표의 "q"는 내부 미지수다: `GearBox`는 q_S, `Lever`는 q_C, `WheelAndAxle`는 q_P, `SimpleGear`는 B의 이상 흐름량, `RackAndPinion`은 R의 이상 흐름량.
- 모든 기구는 이상적(질량 없음, 손실 없음)이라서 에너지를 보존한다 (점성 마찰 μ만 소산한다). 기구 양쪽에 저장 부품이 있으면 종속 상태가 생긴다. 019의 종속 상태 줄이기가 그대로 푼다.
- `SimpleGear`는 Simscape의 friction_model = off, 백래시 끔, 열 포트 없음과 같다. `RackAndPinion`은 friction_model = none과 같다.

### 생성자와 CLI

| 부품 | 키워드 (기본값은 위 표) | CLI 종류 | CLI 키 |
|---|---|---|---|
| `GearBox` | `ratio` | `gear_box` | `ratio` |
| `Lever` | `arm_AC_m`, `arm_BC_m` | `lever` | `arm_AC`, `arm_BC` |
| `WheelAndAxle` | `radius_m`, `orientation` (`:positive`, `:negative`) | `wheel_and_axle` | `R`, `or` (`"positive"`, `"negative"`) |
| `SimpleGear` | `ratio`, `output_direction` (`:opposite`, `:same`), `base_viscous_N_m_s_rad`, `follower_viscous_N_m_s_rad` | `simple_gear` | `ratio`, `rotation_direction` (`"opposite"`, `"same"`), `mu_visc` (두 값 배열 [B, F]) |
| `RackAndPinion` | `parameterization` (`:radius`, `:tooth`), `radius_m`, `teeth_count`, `tooth_spacing_m`, `rack_direction` (`:positive`, `:negative`), `pinion_viscous_N_m_s_rad`, `rack_viscous_N_s_m` | `rack_and_pinion` | `param` (`"radius"`, `"tooth"`), `radius`, `n_teeth`, `x_tooth`, `rack_direction_sign` (`"positive"`, `"negative"`), `mu_visc_P`, `mu_visc_R` |

- CLI 값은 SI 단위다. Simscape 대화 상자의 기본 단위(Rack & Pinion의 radius, x_tooth는 mm)와 다르다. docstring과 CLI 오류 문장에 단위를 적는다.
- `parameterization = :radius`이면 `teeth_count`, `tooth_spacing_m`을 쓰지 않는다 (기본값 그대로 두어도 된다). `:tooth`이면 `radius_m`을 쓰지 않는다.
- 검사 (`ArgumentError`): `GearBox` ratio ≠ 0 (Simscape `assert(ratio~=0)`, 음수 허용); `SimpleGear` ratio > 0 (Simscape가 ratio = −2를 컴파일 오류로 거부한다); arm_AC, arm_BC, R, radius, x_tooth, n_teeth > 0 (Simscape는 n_teeth = 2.5를 받으므로 정수를 요구하지 않는다); μ ≥ 0; 모든 값 유한; 기호와 문자열은 위 표의 값만.

### 부호 확인 (`simscape_mechanisms.m`, `analytic_check.jl`, 2026-11-28)

| 모델 | 구성 (모두 0에서 시작, 원천 값은 t = 0부터 일정) | 시간 | Simscape 대 닫힌 해 (상대) |
|---|---|---|---|
| G1 | 토크 0.1 N·m → 관성 J_S 0.01 − 기어 상자(ratio 5, S − O) − 관성 J_O 0.2, O에 회전 스프링 2와 감쇠기 0.05. 토크 센서는 J_S와 기어 S 사이. 출력 = O | 2 s | 3e-10 |
| L1 | 지렛대 arm_AC 0.1 m, arm_BC 0.3 m. A: 질량 1 kg + 힘 1 N. B: 질량 2 kg + 스프링 100 N/m. C: 질량 0.5 kg + 감쇠기 3 N·s/m. 힘 센서는 지렛대 C와 C 질량 사이. 출력 = C | 1 s | 1e-11 |
| W1 | 바퀴-축 R 0.05 m, positive. A: 토크 0.2 N·m + 관성 0.001. P: 질량 2 kg + 감쇠기 4 + 스프링 30. 힘 센서는 바퀴 P와 질량 사이. 출력 = P | 1 s | 5e-10 |
| W2 | W1과 같고 negative | 1 s | 5e-10 |
| S1 | Simple Gear ratio 2, opposite, μ = [0.002, 0.003]. B: 토크 0.1 + 관성 0.01. F: 관성 0.05 + 회전 스프링 1. 토크 센서는 F와 F 관성 사이. 출력 = F | 2 s | 2e-9 |
| S2 | S1과 같고 same, μ = [0, 0] | 2 s | 1e-9 |
| P1 | Rack & Pinion radius 50 mm, positive, μ_P 0.001, μ_R 0.5. 피니언: 토크 0.2 + 관성 0.001. 랙: 질량 1 kg + 스프링 50 N/m. 힘 센서는 R과 랙 질량 사이. 출력 = 랙 | 1 s | 2e-9 |
| P2 | P1과 같고 negative, tooth (n_teeth 20, x_tooth 5 mm), μ = 0 | 1 s | 1e-10 |

운동 센서는 출력 물체와 기준 사이에 있다. CSV 열: t, 속도, 위치, 센서 흐름량. 기록 101개. 파일 `benchmarks/data/simscape_mechanisms_<이름>.csv`. 모든 모델에 종속 상태가 1개 있다 (시제품 측정).

## 구현할 것

1. 새 파일 `mechanisms.jl` (`GearBox`, `Lever`, `WheelAndAxle`)과 `gears.jl` (`SimpleGear`, `RackAndPinion`). 키워드 생성자, docstring에 식·단위·기본값. 야코비안은 식의 정확한 편미분이다 (시제품의 `evaluate!` 참고).
2. CLI (`network_case.jl`): 부품 표에 위 다섯 부품을 더한다. 문자열 값은 기호로 바꾼다. `mu_visc`는 두 값 배열이어야 한다.
3. 예제 `examples/system/rack_and_pinion.toml`: 모델 P1 (상수 블록 0.2 → `controlled_torque_source`), `physical_network`, method = "bdf", rtol 1e-10, atol 1e-13, t_end = 1, n_steps = 100.
4. 기계 모델 공용 파일 `benchmarks/mechanical_fixtures.jl`: 작업 020 모델(M1~M7, R1~R3)과 021 모델(G1, L1, W1, W2, S1, S2, P1, P2)을 만드는 함수와 닫힌 해. `bench_mechanical.jl`을 이 파일을 쓰도록 옮긴다 (출력 줄은 문자 단위로 그대로). 부품 추가 순서는 각 시제품의 `build()`와 같다.
5. 속도 측정 `benchmarks/compare/mechanical_work_precision.jl` (Nuri 쪽). `electrical_work_precision.jl`과 같은 형식과 시간 측정 방법:
   - 문제: M5, R2, G1, L1, P1. 기준해 `benchmarks/data/mechanical_reference_<이름>.csv` (BigFloat 닫힌 해, 열 t, 속도, 위치, 센서, 기록 101개).
   - 방법: dopri5, bdf, ndf. rtol = 10^(−(3 + m/4)), m = 4, 6, ..., 40 (MATLAB 쪽보다 넓게 잡아 같은 정확도의 점을 충분히 맞춘다). atol = 1e-3 rtol.
   - 정확도: scd = −log10(최대 상대 오차). 출력(속도, 위치, 센서)마다 기록 101개의 최대 절대 오차를 기준해 최대 크기로 나누고 그중 최대.
   - CSV 열: `problem,solver,rtol,atol,scd,nsteps,nfailed,nfevals,time_s` (통계 열은 0).
6. `benchmarks/compare/alternating_timing.jl`의 `MEASUREMENTS`에 `"mechanical"`을 더한다: Nuri 스크립트 위 5번, MATLAB 함수 `simscape_mechanical_timing`, 쌍 dopri5/ode45, bdf/ode15s, ndf/ode15s, 보고만 할 쌍 없음. 파일 맨 위 사용법 주석의 이름 목록도 고친다. MATLAB 쪽(`benchmarks/matlab/simscape_mechanical_timing.m`)은 이미 있다. 번갈아 측정은 검수 에이전트가 실행한다.

## 단위 테스트 (`packages/NuriNetwork/test/mechanisms.jl`)

1. 부품마다 `port_domains`, 내부 미지수 수, 상태·입력·출력 수(0). `Lever` 기본값에서 a = b = 0.5, arms 0.1/0.3에서 a = 0.75, b = 0.25. `RackAndPinion(; parameterization=:tooth)`의 반지름 = 20 · 0.005 / (2π).
2. 검사 오류: `GearBox(; ratio=0)`, `SimpleGear(; ratio=-1)`, `Lever(; arm_AC_m=0)`, `WheelAndAxle(; radius_m=NaN)`, `WheelAndAxle(; orientation=:up)`, `SimpleGear(; output_direction=:left)`, `SimpleGear(; base_viscous_N_m_s_rad=-1)`, `RackAndPinion(; parameterization=:tooth, teeth_count=0)`, `RackAndPinion(; rack_viscous_N_s_m=Inf)`. CLI: `mu_visc = [0.1]` → 오류.
3. 정적 회로 (상태는 운동 센서뿐). 위치량 원천(값 1) − 흐름량 센서 − 기구 입력 포트, 기구 출력 포트 − 감쇠기 D = 2 − 기준, 출력 포트에 운동 센서. DOPRI5 rtol 1e-8, t_end 1, n_steps 1. 끝 기록의 [센서 흐름량, 출력 속도, 출력 위치]가 다음과 1e-12 (상대) 안에서 같다:

| 기구 (입력 → 출력 포트) | 흐름량 센서 | 출력 속도 | 출력 위치 (t = 1) |
|---|---|---|---|
| `GearBox(; ratio=5)` (S → O) | 0.08 | 0.2 | 0.2 |
| `Lever(; arm_AC_m=0.1, arm_BC_m=0.3)` (A → C, B는 기준) | 1.125 | 0.75 | 0.75 |
| `WheelAndAxle()` (A → P) | 0.005 | 0.05 | 0.05 |
| `WheelAndAxle(; orientation=:negative)` | 0.005 | −0.05 | −0.05 |
| `SimpleGear(; base_viscous_N_m_s_rad=0.1, follower_viscous_N_m_s_rad=0.2)` (B → F) | 0.65 | −0.5 | −0.5 |
| `RackAndPinion(; radius_m=0.05, pinion_viscous_N_m_s_rad=0.1, rack_viscous_N_s_m=0.2)` (P → R) | 0.1055 | 0.05 | 0.05 |
| `RackAndPinion(; parameterization=:tooth, rack_direction=:negative)` (P → R) | 2 r² (r = 0.1/(2π)) | −r | −r |

   위치량 원천은 입력 포트 분야의 제어 속도·각속도 원천, 흐름량 센서는 같은 분야의 힘·토크 센서다 (R = 원천 쪽). 감쇠기와 운동 센서는 출력 포트 분야다. 각 값은 에너지 보존(입력 일률 = 감쇠기와 점성 마찰의 소산)과도 맞는다.
4. 기구 양쪽에 저장 부품: G1을 DOPRI5 1e-10으로 풀면 종속 수 1, t = 2의 출력 속도가 닫힌 해와 1e-8 (상대) 안.
5. CLI 예제가 API로 만든 같은 시스템과 `==`로 같다 (020 테스트 5와 같은 방법).

## 벤치마크 (`benchmarks/bench_mechanisms.jl`, 줄 `MECHANISM <모델> <방법> rtol=<값> analytic=<상대 오차> simscape=<상대 차이>`)

| 검사 | 판정 |
|---|---|
| B1 닫힌 해 | G1, L1, W1, W2, S1, S2, P1, P2 × DOPRI5, BDF, NDF × rtol 1e-6, 1e-8, 1e-10 (atol 1e-3 rtol). 속도·위치·센서 출력의 상대 오차 (기록 101개의 최대 절대 오차 / 기준 최대 크기, 세 출력 중 최대) ≤ 아래 표 |
| B2 Simscape | rtol 1e-10 결과와 Simscape CSV의 상대 차이 ≤ 1e-7 |
| B3 종속 수 | 8개 모델 모두 1 |

B1 한계 (`mechanisms_prototype.jl` 측정의 3배를 유효 숫자 1개로 올림. 칸마다 rtol 1e-6, 1e-8, 1e-10):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| G1 | 2e-6, 2e-8, 2e-10 | 3e-5, 6e-7, 2e-8 | 3e-5, 6e-7, 2e-8 |
| L1 | 4e-8, 5e-10, 5e-12 | 3e-7, 8e-9, 2e-10 | 4e-7, 7e-9, 2e-10 |
| W1 | 8e-7, 8e-9, 8e-11 | 2e-5, 4e-7, 9e-9 | 2e-5, 4e-7, 9e-9 |
| W2 | 8e-7, 8e-9, 8e-11 | 2e-5, 4e-7, 9e-9 | 2e-5, 4e-7, 9e-9 |
| S1 | 3e-6, 3e-8, 3e-10 | 4e-5, 1e-6, 2e-8 | 4e-5, 8e-7, 2e-8 |
| S2 | 3e-6, 3e-8, 3e-10 | 4e-5, 1e-6, 3e-8 | 5e-5, 9e-7, 3e-8 |
| P1 | 3e-6, 3e-8, 3e-10 | 4e-5, 6e-7, 2e-8 | 4e-5, 6e-7, 2e-8 |
| P2 | 2e-6, 2e-8, 2e-10 | 1e-5, 3e-7, 5e-9 | 2e-5, 3e-7, 5e-9 |

- 시제품의 rtol 1e-10 결과와 Simscape의 상대 차이는 최대 5.7e-9 (S2 NDF)이다.
- 벤치마크 모델은 시제품의 `build()`와 같은 순서로 부품을 더한다 (운동 센서, 기구, 원천 쪽 물체, 원천, 흐름량 센서, 출력 쪽 물체). 순서가 같아야 BDF·NDF의 걸음이 측정과 같다. 시제품의 바퀴-축과 Rack & Pinion은 패키지와 같은 포트 순서 (A, P), (P, R)과 같은 내부 미지수(직선 쪽 흐름량)로 쟀다 (처음 순서 (P, A), (R, P)와 표가 같았다).

## 허용 의존성

새 의존성 없음.

## 합격 기준

1. 단위 테스트 1~5, 벤치마크 B1~B3 통과.
2. 기존 벤치마크 줄과 CLI 예제 출력 불변 (새 예제의 구조 줄 하나는 예외).
3. 루트 `Pkg.test()` 통과.
4. `mechanical_work_precision.jl`이 CSV를 쓴다 (문제 5개 × 방법 3개 × rtol 19개 = 285줄). 시제품 시험 실행(2026-11-28)에서 rtol 1e-13까지 모든 풀이가 끝났고, 시험 MATLAB CSV와 쌍마다 15개 점이 맞았다 (시간 비 중앙값 0.015~0.035). 속도 판정(번갈아 측정 10회차, 판정 쌍마다 맞춘 점 5개 이상, 모든 점의 시간 비 중앙값 ≤ 1.0)은 검수 에이전트가 한다.

## 기존 테스트 변경

없음. `bench_mechanical.jl`은 공용 파일로 옮기지만 테스트 내용과 한계는 그대로다.

## 범위 밖

- Simple Gear의 효율·마찰 모델, 백래시, 열 포트. Rack & Pinion의 효율 모델과 열 포트 (묶음 3, 마찰·멈춤 벽).
- Slider-Crank (비선형 기구, 내부 강성 1e6 N/m), Cam and Follower, 위치 기반(PB) 기계 라이브러리 (`fl_lib/Translational`, `fl_lib/Rotational`, `fl_lib/Mechanisms`의 AB-PB 블록): 다음 작업.
