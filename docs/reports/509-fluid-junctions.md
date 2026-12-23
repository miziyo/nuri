# 509 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_fluid_systems/fluid_junctions.jl`: TJunctionIL (Crane, Custom, Constant). 내부 미지수 ṁ_A, ṁ_B, ṁ_C, p_I, 상태 K_A, K_B, K_C, 감시 함수 6개 (ṁ_X ∓ ṁ_0).
- `benchmarks/lib_fluid_systems/fluid_junctions_fixtures.jl`, `bench_fluid_junctions.jl`: 탐침 회로, 독립 기준해, Simscape 탐침 비교.
- `packages/NuriNetwork/test/lib_fluid_systems/fluid_junctions.jl`: 매개변수, 모드 판정, 야코비안, 정상 압력차 (시험 32개).
- `benchmarks/data/probe_509_*.csv`, `benchmarks/matlab/probe_509_junctions.m`: PC 탐침 기록 (PR #184의 커밋).

## 테스트 결과

- Simscape 탐침 (6 모드 × 흐름 비 5 × 1, 0.01 kg/s): Custom 난류 1.3e-11, 층류 8.4e-8; Crane 1.6e-11, 8.4e-8; Constant 4.2e-9, 3.6e-4.
  상수 계수 층류 점은 Δp가 1e-3 Pa 정도라 Simscape 절대 허용 오차가 오차를 정한다.
- 모드 전환 계단 (A에서 나뉨 → C에서 나뉨): 8.7e-6 (계단 직후 크기 33.6 Pa 기준).
- 독립 기준해 (고정점 반복): 3.9e-9.

## 509b (TL, MA)

- `fluid_junctions_tl.jl`: TJunctionTL (내부 11개: ṁ×3, p_I, Φ×3, u_I, T_c×3). Simscape (Nuri 물 표): 온도 2.3e-9 K, 압력 0.012 Pa
  (합류 모드만, 손실 2.5–40 Pa). 시험 14개.
- `fluid_junctions_ma.jl`: TJunctionMA (내부 12개: ṁ×3, p_I, Φ×3, ṁ_w×3, T_I, x_w,I). Simscape (Nuri 습공기 표):
  0.2 kg/s 압력 7.8e-4, 온도 0.042 K; 1 kg/s 압력 1.6e-2, 온도 1.05 K. 시험 22개.

## 509c (Y-Junction IL, TL, MA)

- `fluid_junctions_y.jl`: YJunctionIL (`TJunctionIL`을 바탕으로 목표 계수만 흐름 비에 따라 바꿈). TL·MA는 공통 틀
  `JunctionTL{L}`, `JunctionMA{L}`로 붙임 (YJunctionTL, YJunctionMA).
- Simscape (IL, Idelchik): 넓은 기록 6.5e-6, 촘촘한 기록 1.8e-5, 매끄럽게 하기 0/0.01/0.1 8.2e-6. TL·MA 시험 8개 (야코비안, 보존).

## 509c (Cross-Junction IL, TL, MA, Custom 꼴)

- `fluid_junctions_cross.jl`: CrossJunctionIL (내부 5개: ṁ×4, p_I, 상태 K×4, 감시 함수 8개). 14 모드 부호 표와 계수 배정은
  PC 탐침 (probe_509c_cross_il_custom.csv, 모드마다 다른 계수)으로 확인했다. Simscape 22점 최대 4.7e-11.
- TL·MA 공통 틀을 포트 수에 대해 일반화하고 CrossJunctionTL (내부 14개), CrossJunctionMA (내부 15개)를 붙였다.
  시험: IL 21개 (매개변수, 목표 계수, 모드, 야코비안, 정상 압력차), TL·MA 12개 (야코비안, 질량·에너지·수증기 보존).

- Idelchik 꼴 (`loss_model=:idelchik`): PC 탐침 C 공통 42점 (모임·나뉨, 가지 비 0.1–0.9, B/D 비 0.25–4) 최대 4.4e-6.
  남은 차이는 작은 가지 유량 점의 ṁ_th 영향이다.

## 명세와 다른 점

- Rennels, 관성 항은 아직 없다.
- Cross Idelchik은 문서 식과 두 곳이 다르다 (탐침으로 찾음). 모임 가지 계수의 ṁ_D/ṁ_B 항은 포화한 비 y = x′(|ṁ_D|/|ṁ_B|)
  하나로 B는 1 + y, D는 1 + 1/y를 쓴다. 나뉨 가지 계수는 문서의 A′(ṁ_C/ṁ_B · S_B/S_C + 1)²이 아니라 A′(R)(1 + R²)/R²
  (R = 포화한 |ṁ_B/ṁ_C| · S_C/S_B, A′는 Y-Junction과 같은 tanh 꼴)다. C 공통이 아닌 모드는 탐침이 없어 K = 1로 둔다. Y·T의 TL·MA Simscape 대조는 Custom T만 했다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 0.01 kg/s 점이 Simscape와 최대 18배 다름 | 모드 문턱을 문서의 ṁ_th (Re_c)로 둬 작은 유량이 정체 (K = 1)로 남음 | 모드 문턱은 Re_0 (10)의 유량으로 둠 | 해결 |
| Rennels 계수 ±0.003 차이 | 흐름 비 포화의 매끄럽게 하기 식을 모름 | 뒤로 미룸 (촘촘한 탐침: 차이가 x의 2차식) | 미해결 |
| TL 압력 0.5 % 차이 | Nuri 기본 물은 공기 0.5 % | 대조에 공기 0 물 표 | 해결 |
| MA 큰 유량 압력·온도 차이 | ρ̄와 포트 운동 에너지 정의 (추정) | 한계에 반영, 원인 조사 남김 | 미해결 |

## 명세 수정 제안 (docs/tasks는 고치지 않음)

- Y-Junction Idelchik K_main,conv의 분모는 명세의 (1 − r²)⁻¹이 아니라 (1 − r)⁻²다 (PC 탐침으로 확인).

## PC 탐침으로 찾은 식

### 509b PC 탐침으로 찾은 것 (2026-12-23, benchmarks/data/probe_509b_*.csv)

- TL (Nuri 물 표, 공기 0): 섞임은 질량 가중이고 포트 대류는 `port_convection`과 같다 (온도 2.3e-9 K로 맞음).
  분기 모드의 압력은 1e-6 Pa로 맞는다. 합류 모드 (포트 온도가 서로 다름)는 손실 Δp 2.5–40 Pa에 0.012 Pa 차이가 남는다.
  ρ̄ 후보 (세 포트 밀도 평균, ρ(T̄), 점성 평균 방식) 모두 같은 크기라 원인은 아직 모른다.
  Nuri 기본 물 (`DEFAULT_THERMAL_LIQUID`)은 공기 0.5 %라 밀도가 0.5 % 작다. 대조에는 공기 0 물 표를 쓴다.
- MA: 손실 식의 문턱은 ṁ_th = S_min √(2 ρ̄ p̄ (1 − B_lam)), p̄는 세 포트 압력 평균이다 (풀어 낸 값과 3e-5로 맞음).
  ρ̄는 세 포트 절점 밀도 평균이 아니다. PC 진단 (probe_509b_t_ma_diag.csv): 0.2 kg/s에서는 부품 안 (섞인 흐름)
  상태 p̄/(R_I T_I)와 0.1 % 안으로 맞는다. 1 kg/s에서는 어떤 단순 후보도 2 % 안으로 맞지 않는다 (simlog에 내부 변수 없음).
  Nuri는 ρ̄ = p̄/(R(x_w,I) T_I), T_I는 속도 0의 부품 안 온도다.
  포트 온도도 1 kg/s에서 약 1 K (유량 제곱에 비례) 다르다. 유량원·저장조를 포함한 회로 관례 차이로 보인다 (미확인).
  B_0 (모드 문턱 압력비) 기본값은 확인하지 못해 0.999995 (IL의 Re_0/Re_c 비와 같은 유량 비)로 둔다.
  x_w는 질량 가중으로 섞이고 전엔탈피가 보존된다 (포트 온도는 운동 에너지 때문에 몇 K 바뀐다).
- Rennels: 촘촘한 탐침 (흐름 비 0.05 간격)에서 포화는 흐름 비 0.2 (작은 쪽/큰 쪽)다. 포화 밖의 K는 문서 식과
  x = ṁ1/ṁ2의 2차식만큼 다르다 (주관 모임 δ = −0.0052 − 0.0123x + 0.0047x², 잔차 4e-7). 계수 출처는 모른다.
- Rennels 관성: I_A = I_B ≈ 3.569 m⁻¹, I_C ≈ 14.11 m⁻¹ (I = L/S, L = 다른 관 지름/2와 맞음).

### 509c PC 탐침으로 찾은 것 (probe_509c_y_il_fine.csv, probe_509c_y_il_smoothing.csv)

- Y 흐름 비 (|ṁ_C|/|ṁ_B|, |ṁ_A|/|ṁ_B|)는 x′ = clamp(½ + (x − ½)/(1 − f/2), s, 1 − s)로 바꾼다.
  f = smoothing_factor (기본 0.01), s = saturation_ratio (기본 0.2). f = 0이면 단순 자르기 (2e-7로 맞음).
  0.02 간격 82점 최대 1.8e-5 (포화 바로 안 0.22–0.3에 몰림). A′의 비도 바꾼 비를 쓴다.
- Y 대화 상자: area_main 0.01, area_branch 0.004, angle 45, tau, Re_c, Re_0, k_main/branch_converge/diverge (1.12),
  saturation_ratio, smoothing_factor, initial_config (ConvergingToB).
- Cross 대화 상자: area_main 0.01, area_side 0.01, saturation_ratio, smoothing_factor, enable_diverging/converging (켬),
  enable_perpendicular/colliding (끔), k_diverging_straight/turning, k_converging_straight/turning,
  k_perpendicular_straight/turning_in/turning_out, k_colliding_straight/turning (모두 [1.12, 1.12]).
- Cross Idelchik (문서): C 모임은 r = ṁ_A/ṁ_C로 k_A = [1 + r² − r²(1 + r)/(0.75 + 0.25 r)²](r S_C/S_A)⁻²,
  k_B, k_D는 두 가지 유량을 함께 쓴다. C 나뉨은 k_A = 0.4 (ṁ_C/ṁ_A − 1)², k_B = A′ (ṁ_C/ṁ_B · S_B/S_C + 1)².
  탐침 (A 공통)의 K: A에서 나뉨 K_C = 0.025 (모든 비), K_B = K_D = 4.52 → 1.25; A로 모임 K_C = 0.568 (모든 비).
  문서 식과 바로 맞지 않는다 (509c 다음 일).

## 질문

없음.
