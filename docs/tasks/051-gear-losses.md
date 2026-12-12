# 051 — Simscape Driveline 기어 손실 (Simple Gear·Rack & Pinion 효율, Worm Gear, Leadscrew, Cycloidal Drive, Harmonic Drive, Sun-Planet Bevel, Sun-Planet Worm Gear, Differential)

먼저 `AGENTS.md`, `ROADMAP.md`의 "2단계 작업" 표, `docs/simscape-coverage.md`(묶음 2), `docs/tasks/050-planetary-gears.md`(맞물림 손실, 열 처리 구조, 표 구간 모드), `packages/NuriNetwork/src/gears.jl`(`SimpleGear`, `RackAndPinion`), `packages/NuriNetwork/src/planetary_mesh.jl`(`PlanetaryMesh`, 표 구간 모드), `packages/NuriNetwork/src/planetary_gears.jl`(합성 부품), `packages/NuriNetwork/src/network_case.jl`(CLI 키 표)를 읽는다. 참고: `prototypes/051-gears/notes.md`(Simscape 시험 결과), `prototypes/051-gears/models.jl`(시험 모델과 블록 분해), `prototypes/051-gears/nuri_proto.jl`(범용 손실 부품 `MeshG`, 모델 조립 `nuri_system`), `prototypes/051-gears/reference.jl`(독립 기준해), `prototypes/051-gears/measure.jl`(오차 측정), `prototypes/051-gears/static.jl`(단위 테스트 4의 기대값), `prototypes/051-gears/nuri_wp.jl`(속도 시험), `benchmarks/matlab/simscape_gears.m`(Simscape 시험 모델), `benchmarks/matlab/simscape_gears_timing.m`(Simscape 속도 측정). 시제품은 코드 규칙을 따르지 않는다 (짧은 이름, 배열을 만드는 범용 코드). 동작은 이 명세의 글을 따른다. 이 명세에 쓰지 않은 017b~050b의 규칙은 그대로 둔다.

## 목표

1. 기어 블록 9개의 효율 손실 (일정, 온도 의존)을 더한다. 기존 `SimpleGear`, `RackAndPinion`에 손실을 더하고, 새 부품 5개와 합성 부품 3개를 만든다.
2. 시험 모델 16개를 독립 기준해와 Simscape에 비교하고, 같은 정확도의 속도를 Simscape와 비교한다.

## 배경

### 통합 손실 식 (Simscape 시험, `notes.md` 2절)

흐름 (토크 [N·m] 또는 힘 [N])은 마디에서 부품으로 들어가는 값이다 (Nuri `add_flow!`, Simscape branch와 같은 부호). 블록마다 손실 포트 L이 하나 있다. L의 맞물림 흐름 t_L과 이상 흐름 (손실이 없을 때의 값) t_L,ideal 사이에

    t_L c(x) = t_L,ideal,   x = 4 t_L v_rel / p_th
    c(x) = η_d (1 + tanh x)/2 + (1/η_r)(1 − tanh x)/2

- v_rel은 손실 식의 속도다 (아래 표). p_th는 동력 문턱 [W]이다.
- η_d는 L로 동력이 들어갈 때 (x > 0) 쓰는 효율, η_r은 반대 방향의 효율이다. x → +∞이면 t_L = t_ideal/η_d, x → −∞이면 t_L = η_r t_ideal다.
- η_d = η_r = η이면 050의 식 t_L − Trq(t_L, v_rel) = t_ideal과 같다 (같은 식을 다르게 쓴 것이다).
- 효율이 음수여도 식은 그대로다 (Worm Gear의 자기 잠김, `notes.md` 2절 WG6, WG7).
- 모드가 없는 매끄러운 식이다. t_L이 식 안에 있어서 내부 미지수의 비선형 대수식이다.

### 정식화 (모든 블록에 같다)

내부 미지수 2개: t_L (손실 포트의 맞물림 흐름)과 λ (전달 배수). 내부 식 2개:

1. 운동학 제약: Σ_i k_i v_i = 0 (v_i는 포트 i의 속도 [rad/s] 또는 [m/s], k_i는 아래 표의 계수).
2. 손실 식: t_L c(x) − k_L λ = 0. 손실이 없으면 (`:none`) t_L − k_L λ = 0.

맞물림 흐름: 손실 포트 L에 t_L, 전달 포트 j에 k_j λ, 균형 포트 (있으면)에 아래 표의 값. 손실이 없으면 맞물림 흐름의 동력 합이 0이다 (운동학 제약 때문에).

점성: 표의 점성 항 μ (v_i − v_j)를 포트 i에 더하고 포트 j에서 뺀다 (j가 접지면 i에만 더한다). 마찰 모델과 관계없이 있다.

| 블록 (포트 순서) | 제약 계수 k | 손실 포트 L, v_rel | 전달 포트 | 균형 포트 | η_d / η_r | 점성 |
|---|---|---|---|---|---|---|
| `SimpleGear` (B, F) | k_B = 1, k_F = −s g | B, ω_B | F | 없음 | η / η | μ_B ω_B (B), μ_F ω_F (F) |
| `RackAndPinion` (P, R) | k_P = −β r, k_R = 1 | P, ω_P | R | 없음 | η / η | μ_P ω_P (P), μ_R v_R (R) |
| `WormGear` (W, G) | k_W = 1, k_G = −σ R | G, ω_G | W | 없음 | η_GW / η_WG | μ_W ω_W (W), μ_G ω_G (G) |
| `Leadscrew` (S, N) | k_S = 1, k_N = −σ 2π/ℓ | N, v_N | S | 없음 | η_NS / η_SN | μ ω_S (S) |
| `CycloidalDrive` 링 고정 (B, F) | k_B = r, k_F = 1 | B, ω_B | F | 없음 | η_FB / η_BF | 없음 |
| `CycloidalDrive` 링 회전 (B, R, F) | k_B = r, k_R = −(1 + r), k_F = 1 | B, ω_B (절대) | F | R: −t_B − λ | η_FB / η_BF | 없음 |
| `SunPlanetBevel` (C, P, S) | k_C = −1, k_P = −σ g, k_S = 1 | S, ω_S − ω_C | P | C: −t_S | η / η | μ (ω_S − ω_C) (S − C) |
| `SunPlanetWormGear` (C, W, S) | k_C = −1, k_W = −σ/R, k_S = 1 | S, ω_S − ω_C | W | C: −t_S | η_GW / η_WG | μ_WC ω_W (W), μ_SC (ω_S − ω_C) (S − C) |

- `SimpleGear`: s = −1 (`:opposite`), +1 (`:same`). g = ratio. 제약은 기존과 같다 (ω_B − s g ω_F = 0).
- `RackAndPinion`: β = +1 (`:positive`), −1 (`:negative`). r = 피니언 반지름 [m]. 제약은 기존과 같다 (v_R = β r ω_P).
- `WormGear`: σ = +1 (오른나사), −1 (왼나사). R = ratio (웜 회전수 / 기어 회전수).
- `Leadscrew`: σ = +1 (오른나사), −1 (왼나사). ℓ = 리드 [m/rev].
- `CycloidalDrive`: r = (n_R − n_C)/n_C. n_C는 사이클로이드 디스크 이 수, n_R은 링 핀 수 (n_R > n_C).
- `SunPlanetBevel`: σ = +1 (`:left`), −1 (`:right`). g = ratio (N_P/N_S).
- `SunPlanetWormGear`: σ = +1 (오른나사), −1 (왼나사, `notes.md` 4절 SW3). R = ratio.
- 링 회전 Cycloidal의 손실 속도는 B의 절대 속도다 (ω_B − ω_R가 아니다. `notes.md` 2절 CDR1 1.8e-11).
- Cycloidal 효율 이름: Simscape 문서는 B가 구동하면 `eff_BF`라고 쓰지만, 시험에서는 B로 동력이 들어갈 때 (x > 0) `eff_FB`를 쓴다 (`notes.md` 2절). 위 표가 시험 결과다. Nuri 키워드 이름은 Simscape 매개변수 이름을 따른다 (`efficiency_bf`, `efficiency_fb`).
- 이 표로 시제품이 모든 블록을 풀고 Simscape와 1.6e-9 안에서 맞는다 (아래 "시험 모델", 16개 모델).
- Worm Gear와 Sun-Planet Worm Gear의 `:temperature`는 Simscape 비교 모델이 없다. 같은 두 표 식을 LS1 (Leadscrew)과 CD2가 검증한다.

### 효율의 기하 매개변수 (Worm Gear, Sun-Planet Worm Gear, Leadscrew)

`parameterization = :geometry`이면 효율을 압력각 (Worm) 또는 나사산 반각 (Leadscrew) α, 리드각 λ_L, 마찰 계수 k에서 계산한다:

    η_WG = (cos α − k tan λ_L)/(cos α + k/tan λ_L)
    η_GW = (cos α − k/tan λ_L)/(cos α + k tan λ_L)

- 음수인 η_GW는 0으로 자른다 (`notes.md` 2절 WG5). η_WG는 자르지 않는다 (WG7).
- Leadscrew는 η_SN = η_WG 식, η_NS = η_GW 식이다 (같은 자르기. LS2 2.7e-13).
- `parameterization = :efficiencies`이면 두 효율을 그대로 쓴다. 음수도 자르지 않는다 (WG6).
- 기하 매개변수는 `:constant`에서만 쓴다. `:temperature`는 효율표를 쓴다.

### 열 처리 구조 (`:temperature`, 050과 같은 구조)

- 손실 부품은 열 질량을 갖지 않는다. 마지막 포트 H (열)의 온도 T_H로 효율을 정하고, 열 Q [W]를 H로 내보낸다 (H에서 부품으로 들어가는 흐름은 −Q). 이유는 050 "열 처리 구조"와 같다 (종속 상태 처리의 선형 가정).
- 열 (`notes.md` 5절, 16개 모델에서 확인):

      Q = (t_L − k_L λ) v_rel + Σ 점성 항의 μ (v_i − v_j)²

  링 고정 블록과 운반대 기준 블록에서는 Q가 부품으로 들어온 동력 합과 같다. **링 회전 Cycloidal에서는 다르다** (동력 합은 (t_B − r t_F)(ω_B − ω_R), Simscape는 (t_B − r t_F) ω_B). 동력 합으로 계산하면 CD2 끝 온도가 381.0 K, Simscape는 394.4 K다. 위 식으로는 상대 차이 2.9e-10이다. 따라서 에너지 보존 시험을 링 회전 Cycloidal에 쓰지 않는다.
- 효율표: 온도표 `temperature_table_K` 하나와 효율표 (η가 하나인 블록은 하나, 둘인 블록은 둘). 표 구간 모드는 050과 같다 (아래 "표 구간 모드").
- Simscape 블록의 열 질량은 새 합성 부품 `ThermalGear`가 맡는다 (아래 "구현할 것" 3). CLI는 `:temperature` 블록을 자동으로 감싼다.

### Jacobian (시제품 `evaluate!`)

th = tanh x, c = η_d (1 + th)/2 + (1 − th)/(2 η_r), c_x = (η_d − 1/η_r)(1 − th²)/2.

- 손실 식 잔차 R = t_L c − k_L λ:
  ∂R/∂t_L = c + t_L c_x 4 v_rel/p_th, ∂R/∂λ = −k_L, ∂R/∂v_rel = t_L c_x 4 t_L/p_th (v_rel의 각 포트 속도로 나눈다: +는 L, −는 기준 포트),
  ∂R/∂T = t_L (η_d' (1 + th)/2 − η_r' (1 − th)/(2 η_r²)) (η'은 표 구간의 기울기, 표 밖 0).
- 열 흐름 −Q: ∂Q/∂t_L = v_rel, ∂Q/∂λ = −k_L v_rel, ∂Q/∂v_L = t_L − k_L λ (기준 포트는 반대 부호), 점성 항은 2μ(v_i − v_j).

### 시험 모델 (`models.jl`, `simscape_gears.m`, 2026-12-12, Simscape ode15s RelTol 1e-10, AbsTol 1e-12)

바깥 포트마다 관성 J (회전 [kg m²], 직선 [kg], 처음 속도 0), 기준으로 가는 감쇠 b, 흐름 τ = bias + amp sin(w t)를 둔다. 4 s, 기록 201개. 온도 의존 모델은 H → 열저항 2 K/W → 온도 원천 295 K이고, H의 온도를 함께 출력한다. 온도표는 모두 [280, 300, 320, 340] K, p_th는 모두 0.5 W (RP2만 0.3 W)다.

| 모델 | 블록과 매개변수 | 바깥 포트 (J, b, bias, amp, w) |
|---|---|---|
| SG1 | `SimpleGear` g 3, opposite, 일정 η 0.9, μ [0.01, 0.02] | B (0.01, 0, 0, 2, 3), F (0.05, 0.2, −0.5, 0.3, 2) |
| RP1 | `RackAndPinion` r 0.05 m, positive, 온도 η표 [0.95, 0.9, 0.85, 0.8], μ_P 0.01, μ_R 0.5, m 2 J/K, T₀ 299 K | P (0.01, 0, 0, 4, 3), R 직선 (2, 5, −10, 0, 0) |
| RP2 | `RackAndPinion` 이 수 20, 이 간격 5 mm, negative, 일정 η 0.85, p_th 0.3, μ_P 0.01, μ_R 0.5 | P (0.01, 0, 0, 2, 3), R 직선 (1, 2, −5, 0, 0) |
| WG1 | `WormGear` R 10, 왼나사, 기하 (압력각 17.5°, 리드각 20°, k 0.08), μ [0.01, 0.05] | W (0.002, 0, 0, 0.5, 4), G (0.1, 0.5, −1, 0, 0) |
| WG2 | `WormGear` R 8, 오른나사, 효율 직접 η_WG 0.7, η_GW −0.2 (자기 잠김), μ 0 | W (0.002, 0.01, 0, 0.2, 3), G (0.1, 0.2, 0, 1.5, 2) |
| LS1 | `Leadscrew` ℓ 0.01 m, 오른나사, 온도 η_SN표 [0.8, 0.75, 0.7, 0.65], η_NS표 [0.5, 0.45, 0.4, 0.35], μ 0.001, m 2, T₀ 299 | S (0.001, 0, 0, 0.5, 3), N 직선 (5, 50, −50, 0, 0) |
| CD1 | `CycloidalDrive` 20/24, 링 고정, 일정 η_BF 0.9, η_FB 0.3 | B (0.002, 0, 0, 1, 3), F (0.1, 0.5, −1, 2, 1) |
| CD2 | `CycloidalDrive` 20/24, 링 회전, 온도 η_BF표 [0.95, 0.9, 0.85, 0.8], η_FB표 [0.4, 0.35, 0.3, 0.25], m 1, T₀ 299 | B (0.002, 0, 0, 2, 3), R (0.05, 0.3, 0, 0, 0), F (0.1, 0.5, −1, 0, 0) |
| HD1 | `HarmonicDrive` 100/102, 링 고정, 일정 η 0.85, μ [0.001, 0.01] | B (0.0011, 0, 0, 0.2, 5), F (0.5005, 2, −5, 0, 0) |
| HD2 | `HarmonicDrive` 100/102, 링 회전, 온도 η표 SP [0.95, 0.9, 0.85, 0.8], RP [0.97, 0.94, 0.9, 0.85], μ [0.001, 0.002], m 2, T₀ 299 | B (0.001, 0, 0, 0.3, 5), F (0.5, 2, −5, 0, 0), C (0.2, 3, 0, 0, 0) |
| HD3 | `HarmonicDrive` 100/102, 링 고정, 일정 η 0.9, 관성 옵션 (wave generator 0.002, flexspline 0.03) | B (0.001, 0, 0, 0.3, 5), F (0.2, 1, −2, 0, 0) |
| HD4 | `HarmonicDrive` 100/102, 링 회전, 일정 η [0.95, 0.97], 관성 옵션 (0.002, 0.03, circular spline 0.05) | B (0.001, 0, 0, 0.3, 5), F (0.5, 2, −5, 0, 0), C (0.2, 3, 0, 0, 0) |
| BV1 | `SunPlanetBevel` g 1.5, right, 일정 η 0.9, μ 0.01 | C (0.05, 0.2, 0, 0, 0), P (0.002, 0.01, 0, 0, 0), S (0.01, 0, 0, 2, 3) |
| SW1 | `SunPlanetWormGear` R 10, 오른나사, 효율 직접 η_WG 0.8, η_GW 0.5, μ_WC 0.01, μ_SC 0.005 | C (0.05, 0.2, 0, 0, 0), W (0.001, 0, 0, 0.3, 3), S (0.02, 0.1, −0.5, 0, 0) |
| DF1 | `Differential` cd 4, right, 일정 η [0.85, 0.92], μ [0.01, 0.02], 관성 (J_sun 0.001, r_S 0.05, J_C 0.002, J_P 1e-4, m_P 0.2) | D (0.01, 0, 0, 5, 2), S1 (0.5, 1, 0, 0, 0), S2 (0.5, 2, −1, 0, 0) |
| DF2 | `Differential` cd 4, left, 온도 η표 [0.95, 0.9, 0.85, 0.8], [0.97, 0.94, 0.9, 0.85], μ [0.01, 0.02], m 4, T₀ 299 | D (0.01, 0, 0, 5, 2), S1 (0.5, 1, 0, 0, 0), S2 (0.5, 2, −1, 0, 0) |

- HD1은 Harmonic의 관성 옵션을 쓰지 않고 바깥 관성에 더해 둔다 (Simscape 쪽 J 0.0011, 0.5005). 관성 옵션은 HD3, HD4가 맡는다.
- 출력: 바깥 포트의 속도 (위 표 순서), 온도 의존 모델은 끝에 T_H [K]. fixture는 운동 센서의 속도 행과 온도 센서 행을 고른다 (시제품 `nuri_columns`).
- 기준해 (`reference.jl`): 모든 마디의 속도와 T를 상태로 두는 줄인 상미분방정식이다. 우변마다 가속도와 (t_L, λ)를 Newton으로 구하고, NuriODE DOPRI5 rtol 1e-13 (atol 1e-15)으로 적분한다. 기록 간격마다 다시 시작하고, 온도가 효율표의 점을 지나는 시각을 이분법으로 찾아 다시 시작한다. 기준해 자체 오차 (rtol 1e-12 해와 비교): 최대 8.0e-13 (DF2).
- Simscape 대 기준해: SG1 6.4e-10, RP1 3.3e-10, RP2 1.5e-9, WG1 4.5e-10, WG2 3.6e-10, LS1 1.2e-10, CD1 1.3e-9, CD2 2.9e-10, HD1 3.9e-10, HD2 4.4e-10, HD3 3.1e-10, HD4 4.2e-10, BV1 6.6e-10, SW1 3.6e-10, DF1 3.7e-10, DF2 1.9e-10.
- 파일: `benchmarks/data/gears_reference_<이름>.csv`, `benchmarks/data/simscape_gears_<이름>.csv`. 열: `t_s`, `w_<포트>`..., (`temperature_k`). 직선 포트의 열도 `w_<포트>` [m/s]다.

## 구현할 것

1. 새 파일 `packages/NuriNetwork/src/gear_loss.jl`: 통합 손실 식의 공용 도우미.
   - 손실 계수 c(x)와 그 미분, 효율 (일정 또는 표 구간 모드)과 기울기, 기하 효율 (위 식과 자르기)을 계산하는 함수.
   - 표 구간 모드의 감시 함수, `next_mode`, `settled_mode` 도우미 (050 `PlanetaryMesh`와 공유해도 된다. `PlanetaryMesh` 결과는 비트 단위로 같아야 한다).
   - **`evaluate!`는 힙 할당이 없어야 한다.** 포트 수가 2~3으로 정해져 있으므로 블록마다 식을 스칼라로 쓴다 (시제품 `MeshG`의 배열 코드를 옮기지 않는다). 단위 테스트 12가 `@allocated`로 확인한다.
2. 기존 `SimpleGear`, `RackAndPinion` (`gears.jl`)에 손실을 더한다.
   - 새 키워드: `friction_model=:none` (`:none`, `:constant`, `:temperature`), `efficiency`, `power_threshold_W`, `temperature_table_K`, `efficiency_table` (기본값은 아래 "Simscape 기본값").
   - **`:none`이면 지금 코드를 그대로 쓴다** (내부 미지수 1개, 같은 식, 같은 Jacobian. 기존 벤치마크 줄과 테스트가 비트 단위로 같아야 한다). `is_linear`도 지금처럼 true다.
   - `:constant`, `:temperature`이면 내부 미지수 2개 (t_L, λ), 위 "정식화"의 식. `:temperature`이면 셋째 포트 H (열)와 표 구간 모드.
   - 기존 생성자 검사와 오류 문장을 바꾸지 않는다. 새 키워드의 검사만 더한다.
3. 새 파일 `packages/NuriNetwork/src/gear_blocks.jl`: 부품 (`Component`) 5개. 내보낸다.
   - `WormGear`, `Leadscrew`, `CycloidalDrive`, `SunPlanetBevel`, `SunPlanetWormGear`. 포트는 위 표의 순서이고 `:temperature`이면 끝에 H.
   - `CycloidalDrive(; ring_rotation=false)`: true면 포트 (B, R, F).
   - 내부 미지수 2개. `:none`이면 손실 식이 t_L − k_L λ = 0이고 `is_linear`가 true다 (`:none`에서도 점성은 있다).
   - 키워드와 기본값은 아래 "Simscape 기본값".
4. 새 파일 `packages/NuriNetwork/src/gear_assemblies.jl`: 합성 부품 (`CompositeComponent`) 3개. 내보낸다.
   - `ThermalGear(gear; thermal_mass_J_K=50, initial_temperature_K=300)`: 마지막 포트가 H (열)인 기어 부품 (위 7개 중 `:temperature`인 것)과 그 H에 붙인 `ThermalMass(; mass_kg=thermal_mass_J_K, specific_heat_J_kg_K=1, initial_temperature_K)`. 바깥 포트는 기어 부품의 포트와 같다. 하위 이름 끝: `gear`, `thermal_mass`. 기어 부품이 `:temperature`가 아니면 `ArgumentError`.
   - `HarmonicDrive`: 아래 "합성 블록".
   - `Differential`: 아래 "합성 블록".
5. CLI (`network_case.jl`): 아래 "CLI" 절.
6. 예제 `examples/system/worm_gear.toml`: 모델 **WG1** (블록 `sine_wave` 둘 (W 토크, G의 상수 −1 N·m는 진폭 0, bias −1) → `physical_network`), method = "dopri5", rtol 1e-8, atol 1e-11, t_end = 4, n_steps = 200. 예제를 모두 도는 기존 검사 세 개를 확인한다: `bench_system_speed.jl` 이름 목록에 `worm_gear`, `system_speed.jl`의 "희소와 밀집 BDF 끝 값", `sparse_network.jl`.
7. 공용 파일 `benchmarks/gear_fixtures.jl`: 시험 모델 (패키지 부품을 쓴다), 출력 행 선택, 기준·Simscape CSV 읽기, 상대 오차. 회로망의 부품 추가 순서는 시제품 `nuri_system`과 같다 (운동 센서 → 기어 → 기어 안 관성 → 바깥 관성, 감쇠, 원천 → 열 부품). 시제품의 `gj_*` (관성 옵션을 쓰는 HD3, HD4, DF1)와 `heat`는 합성 부품 (`HarmonicDrive`, `Differential`, `ThermalGear`) 안으로 들어간다. HD1은 관성 옵션을 쓰지 않는다 (`inertia=false`, 바깥 관성 B 0.0011, F 0.5005 하나씩. 시제품도 2026-12-12에 이 배치로 고쳤다).
8. 속도 측정 `benchmarks/compare/gears_work_precision.jl` (시제품 `nuri_wp.jl`과 같은 정의): 문제 16개, dopri5 m = 4, 6, ..., 48, bdf·ndf m = 4, 6, ..., 46.
9. `alternating_timing.jl`의 `MEASUREMENTS`의 `"gears"` 항목 (검수 에이전트가 시험 측정용으로 넣었다)의 `nuri_script`를 `benchmarks/compare/gears_work_precision.jl`로 바꾸고 그 위 주석을 고친다. 사용법 주석의 이름 목록에 `gears`를 더한다.

## Simscape 기본값과 키워드 (R2026a `sdl_lib`, 검수 에이전트 확인)

열거형 (CLI 값은 이름, Simscape 값은 괄호 안 정수):
- `sdl.enum.gear_friction`: `none` (1), `constant` (2), `thermal` (3) → `:none`, `:constant`, `:temperature`. Rack & Pinion, Worm Gear, Leadscrew, Cycloidal Drive, Sun-Planet Bevel, Sun-Planet Worm Gear, Differential, 링 회전 Harmonic Drive (`friction_model_cs_rotate`)가 쓴다.
- `sdl.enum.gear_efficiencies_load`: `off` (1), `constant` (2), `loadDependent` (3), `temperature` (4), `temperatureLoad` (5) → `off` `:none`, `constant` `:constant`, `temperature` `:temperature`. `loadDependent`, `temperatureLoad`는 CLI 오류 (051a). Simple Gear와 링 고정 Harmonic Drive (`friction_model`)가 쓴다.
- `sdl.enum.efficiency_geometry` (Worm, Sun-Planet Worm)와 `sdl.enum.frictionParameterization` (Leadscrew): `geometry` (1), `efficiencies` (2) → `:geometry`, `:efficiencies`.
- `sdl.enum.handedness`: `right` (1), `left` (2) → `:right`, `:left`. `sdl.enum.sun_planet_bevel_orientation`과 `sdl.enum.differential_orientation`: `left` (1), `right` (2).

공통: 온도표 `temperature_TLU` → `temperature_table_K` 기본값 [280, 300, 320]. 문턱 `pwr_thr` → `power_threshold_W` 기본값 0.001. `thermal_mass` → `thermal_mass_J_K` 50, 처음 온도 → `initial_temperature_K` 300 (부품 블록의 CLI 키 `temperature`, 합성 블록의 CLI 키 `T_init`). `friction_model` 기본값은 모두 `:none`.

| 블록 | CLI 키 → Nuri 키워드 (기본값) |
|---|---|
| `SimpleGear` (새 키) | `friction_model` (gear_efficiencies_load), `efficiency` → `efficiency` (0.8), `pwr_thr`, `temperature_TLU`, `efficiency_TLU` → `efficiency_table` ([0.95, 0.9, 0.85]), `thermal_mass`, `temperature` |
| `RackAndPinion` (새 키) | `friction_model` (gear_friction), `efficiency` (0.8), `pwr_thr`, `temperature_TLU`, `efficiency_TLU` → `efficiency_table` ([0.95, 0.9, 0.85]), `thermal_mass`, `temperature` |
| `WormGear` | `ratio` → `ratio` (25), `thread_type` → `thread_direction` (`:right`), `friction_model`, `friction_parameterization` → `parameterization` (`:geometry`), `pr_ang` → `pressure_angle_deg` (17.5), `lead_ang` → `lead_angle_deg` (20), `fr_coeff` → `friction_coefficient` (0.08), `eff_wg` → `efficiency_wg` (0.74), `eff_gw` → `efficiency_gw` (0.65), `pwr_thr`, `temperature_TLU`, `efficiency_wg_TLU` → `efficiency_wg_table` ([0.75, 0.65, 0.6]), `efficiency_gw_TLU` → `efficiency_gw_table` ([0.5, 0.45, 0.4]), `mu_visc` → `worm_viscous_N_m_s_rad`, `gear_viscous_N_m_s_rad` ([0, 0], 순서 [W, G]), `thermal_mass`, `temperature` |
| `Leadscrew` | `Lead` → `lead_m` (0.015), `helix_type` → `thread_direction` (`:right`), `friction_model`, `friction_parameterization` → `parameterization` (`:geometry`), `lambda` → `lead_angle_deg` (15), `alpha` → `thread_half_angle_deg` (14.5), `fr_coeff` → `friction_coefficient` (0.08), `eff_sn` → `efficiency_sn` (0.75), `eff_ns` → `efficiency_ns` (0.45), `pwr_thr`, `temperature_TLU`, `efficiency_sn_TLU` → `efficiency_sn_table` ([0.75, 0.65, 0.6]), `efficiency_ns_TLU` → `efficiency_ns_table` ([0.5, 0.45, 0.4]), `mu_visc` → `screw_viscous_N_m_s_rad` (0), `thermal_mass`, `temperature` |
| `CycloidalDrive` | `model_ring_rotation` → `ring_rotation` (false), `n_cycloid` → `cycloid_teeth` (20), `n_ring` → `ring_teeth` (24), `friction_model`, `eff_BF` → `efficiency_bf` (0.9), `eff_FB` → `efficiency_fb` (0.05), `pwr_thr`, `temperature_TLU`, `efficiency_BF_TLU` → `efficiency_bf_table` ([0.95, 0.85, 0.8]), `efficiency_FB_TLU` → `efficiency_fb_table` ([0.1, 0.05, 0.03]), `thermal_mass`, `temperature` |
| `SunPlanetBevel` | `ratio` (2), `assembly_orientation` → `orientation` (`:left`), `friction_model`, `efficiency` (0.9), `pwr_thr`, `temperature_TLU`, `efficiency_TLU` → `efficiency_table` ([0.95, 0.9, 0.85]), `mu_visc` → `viscous_N_m_s_rad` (0), `thermal_mass`, `temperature` |
| `SunPlanetWormGear` | `WormGear`와 같은 키와 기본값. 단 `mu_visc` → `worm_carrier_viscous_N_m_s_rad`, `sun_carrier_viscous_N_m_s_rad` ([0, 0]) |
| `HarmonicDrive` | `model_circular_spline_rotation` → `ring_rotation` (false), `n_ellipse` → `flexspline_teeth` (100), `n_circle` → `circular_spline_teeth` (102), 링 고정: `friction_model` (gear_efficiencies_load), `efficiency` (0.95), `pwr_thr` (0.001), `efficiency_TLU` → `efficiency_table` ([0.95, 0.9, 0.85]); 링 회전: `friction_model_cs_rotate` (gear_friction), `efficiency_wffr` → `ring_rotation_efficiency` ([0.96, 0.98]), `pwr_thr_wrfr` → `ring_rotation_power_threshold_W` ([0.001, 0.001]), `efficiency_wf_TLU` → `wave_flex_efficiency_table` ([0.95, 0.9, 0.85]), `efficiency_rf_TLU` → `ring_flex_efficiency_table` ([0.95, 0.9, 0.85]); 공통: `temperature_TLU`, `mu_visc` → `viscous_N_m_s_rad` ([0, 0]), `thermal_mass`, `T_init`, `model_inertia` → `inertia` (false), `wave_generator_inertia` → `wave_generator_inertia_kg_m2` (0.001), `flexspline_inertia` → `flexspline_inertia_kg_m2` (0.0005), `ring_inertia` → `circular_spline_inertia_kg_m2` (0.001) |
| `Differential` | `driveshaft_location` → `driveshaft_location` (`:right`), `cd_ratio` → `carrier_ratio` (4), `friction_model`, `efficiency` ([0.85, 0.92]), `pwr_thr` ([0.001, 0.001]), `temperature_TLU`, `efficiency_ss_TLU` → `sun_sun_efficiency_table` ([0.95, 0.9, 0.85]), `efficiency_cd_TLU` → `carrier_drive_efficiency_table` ([0.95, 0.9, 0.85]), `mu_visc` → `viscous_N_m_s_rad` ([0, 0]), `thermal_mass`, `T_init`, `model_inertia` → `inertia` (false), `sun_inertia` → `sun_inertia_kg_m2` (0.001), `sun_radius` → `sun_radius_m` (0.01), `carrier_inertia` → `carrier_inertia_kg_m2` (0.001), `planet_inertia` → `planet_inertia_kg_m2` (0.001), `planet_mass` → `planet_mass_kg` (0.001) |

- Harmonic Drive의 링 고정 효율 셋 (`efficiency`, `power_threshold_W`, `efficiency_table`)은 `SimpleGear`로, 링 회전 셋은 두 `PlanetaryMesh`로 간다.
- Julia `HarmonicDrive`의 마찰 모델 키워드는 `friction_model` 하나다 (`:none`, `:constant`, `:temperature`). CLI만 링 옵션에 따라 두 키 (`friction_model`, `friction_model_cs_rotate`) 중 하나를 읽는다.
- **쓰지 않는 매개변수도 모든 블록에서 늘 검사한다** (050과 같이 단순하게). 예: `WormGear(; efficiency_wg=0)`은 `parameterization=:geometry`여도 오류, `lead_angle_deg=90`은 `:efficiencies`여도 오류. 효율표도 `:constant`에서 검사한다. 예외: 계산한 η_WG ≠ 0 검사는 `:geometry`에서만 한다.
- Sun-Planet Worm Gear의 `mu_visc[1]`은 W의 절대 속도에 걸린다 (이름과 달리 운반대 기준이 아니다. `notes.md` 2절 SW 시험).
- 기하 매개변수의 각도 키워드는 도 [deg]다 (Simscape 단위 그대로. 기존 `shift_deg`와 같은 방식).

### 검사 (`ArgumentError`, 모든 수는 유한, Simscape 시험 2026-12-12)

- 공통: `power_threshold_W > 0`, 점성 ≥ 0, 표 길이 2 이상이고 온도표와 효율표 길이가 같음, 온도 > 0이고 엄격히 증가, 표의 효율 0 < η ≤ 1. friction_model은 정해진 셋. 방향·나사·배치 기호는 정해진 둘.
- `SimpleGear`, `RackAndPinion`, `SunPlanetBevel`, 링 고정 `HarmonicDrive`: 0 < efficiency ≤ 1.
- `WormGear`, `SunPlanetWormGear`: ratio ≥ 1. 효율 직접: 0 < η_WG ≤ 1, η_GW ≤ η_WG (η_GW는 0이나 음수도 된다). 기하: 0 < 각도 < 90, 마찰 계수 > 0, 계산한 η_WG ≠ 0 (1/η_r 때문에. Simscape에는 없는 검사).
- `Leadscrew`: lead > 0. 효율과 기하 검사는 Worm과 같다 (η_SN이 η_WG 자리). Simscape에서 확인한 것은 lead > 0과 표 효율 > 0뿐이다. η_NS ≤ η_SN과 각도 범위는 Worm과 같다고 가정했다.
- `CycloidalDrive`: 이 수 > 0, ring_teeth > cycloid_teeth, 0 < η_BF ≤ 1, 0 < η_FB ≤ 1.
- `SunPlanetBevel`: ratio > 0.
- `HarmonicDrive`: 이 수 > 0, circular_spline_teeth > flexspline_teeth, 링 회전이면 circular < 2 · flexspline. 벡터 길이 2. 관성 옵션이면 관성 > 0.
- `Differential`: carrier_ratio > 0, 벡터 길이 2. 관성 옵션이면 관성, 반지름, 질량 > 0.
- `ThermalGear`, 합성 블록: `thermal_mass_J_K > 0`, `initial_temperature_K > 0`.
- 기존 `SimpleGear`, `RackAndPinion` 검사와 오류 문장은 바꾸지 않는다.

### `==` 비교 (기존 테스트)

`mechanisms.jl` 78~84줄은 CLI 결과를 `SimpleGear(...)`, `RackAndPinion(...)`과 `==`로 비교한다. 불변 구조체의 기본 `==`는 필드를 `===`로 비교하므로, 표를 `Vector` 필드로 저장하면 이 테스트가 깨진다. 표는 `Vector{Float64}` 필드로 두고 두 타입 (그리고 새 부품 5개)에 필드별 `==`를 정의한다 (타입이 정해지지 않은 튜플 필드는 `evaluate!`에서 할당을 만들 수 있어서 쓰지 않는다). 기존 테스트를 바꾸지 않는다.

## CLI (`network_case.jl`)

- 새 타입: `worm_gear`, `leadscrew`, `cycloidal_drive`, `sun_planet_bevel`, `sun_planet_worm_gear`, `harmonic_drive`, `differential`. 기존 `simple_gear`, `rack_and_pinion`에 새 키를 더한다. 키는 위 표의 Simscape 이름이다.
- `friction_model` 값은 블록마다 위 열거형 표로 옮긴다 (`simple_gear`와 링 고정 `harmonic_drive`는 gear_efficiencies_load, 나머지는 gear_friction). 오류 문장은 기존 형식: "unknown gear friction model viscous; available: none, constant, thermal" (gear_efficiencies_load는 "available: off, constant, temperature"). `loadDependent`, `temperatureLoad`는 "gear efficiency model loadDependent is not supported" 오류.
- 부품 블록 7개 (`simple_gear`, `rack_and_pinion`, `worm_gear`, `leadscrew`, `cycloidal_drive`, `sun_planet_bevel`, `sun_planet_worm_gear`): 마찰 모델이 `:temperature`이면 CLI가 부품을 `ThermalGear(gear; thermal_mass_J_K, initial_temperature_K)`로 감싼다 (키 `thermal_mass`, `temperature`). 다른 마찰 모델에서는 이 두 키를 받되 쓰지 않는다 (Simscape도 쓰지 않는다).
- `harmonic_drive`: `model_circular_spline_rotation`이 false면 `friction_model`, true면 `friction_model_cs_rotate`를 쓴다. 쓰지 않는 키는 받되 쓰지 않는다.
- 논리값 키 (`model_ring_rotation`, `model_circular_spline_rotation`, `model_inertia`)는 Bool이어야 한다 (기존 `model_inertia`와 같은 검사).
- `mu_visc` 두 원소 키 (`worm_gear`, `sun_planet_worm_gear`, `harmonic_drive`, `differential`)는 길이 2 배열이어야 한다.

## 합성 블록

### `HarmonicDrive` (Simscape Harmonic Drive)

- 링 고정 (`ring_rotation=false`, 기본): 바깥 포트 (B, F) (, H). 하위 부품 `SimpleGear(; ratio = n_E/(n_C − n_E), output_direction=:opposite, friction_model, efficiency, power_threshold_W, base_viscous = μ[1], follower_viscous = μ[2], temperature_table_K, efficiency_table)`, 하위 이름 `simple_gear`. n_E는 플렉스스플라인 이 수, n_C는 서큘러 스플라인 이 수 (n_C > n_E). `notes.md` 2절 HD1 5.6e-13.
- 링 회전 (`ring_rotation=true`): 바깥 포트 (B, F, C) (, H). Planetary Gear와 같은 분해 (`notes.md` 2절, 블록 대 블록 1e-14): rs = n_E/(n_C − n_E), 안쪽 마디 P, `PlanetaryMesh(; kind=:sun_planet, ratio=(rs − 1)/2)` (C, P, B), `PlanetaryMesh(; kind=:ring_planet, ratio=2 rs/(rs − 1))` (C, P, F). 하위 이름 `sun_planet`, `ring_planet`. 효율·문턱·점성 벡터 순서 [SP, RP] (Simscape `efficiency_wffr`, `pwr_thr_wrfr`, `mu_visc`), 효율표: `efficiency_wf_TLU` → SP, `efficiency_rf_TLU` → RP (HD2로 확인, 두 표가 달라서 배정이 드러난다).
- `:temperature`이면 `ThermalMass` 하나 (하위 이름 `thermal_mass`)를 H에 단다.
- 관성 옵션 (`inertia=true`, Simscape `model_inertia`): B에 wave generator 관성, F에 flexspline 관성, 링 회전이면 C에 circular spline 관성 (`Inertia`, 하위 이름 `inertia_B`, `inertia_F`, `inertia_C`, 이 순서). HD3 (링 고정)과 HD4 (링 회전)로 확인했다 (Simscape와 3.1e-10, 4.2e-10). 링 고정이면 ring 관성은 쓰지 않는다.
- `composite_parts` 순서: 기어 부품 (`simple_gear` 또는 `sun_planet`, `ring_planet`) → 관성 → `thermal_mass`.
- 링 회전에는 rs > 1, 즉 n_C < 2 n_E가 필요하다 (`ring_planet` 비 2 rs/(rs − 1) > 1). 아니면 `ArgumentError`.

### `Differential` (Simscape Differential, `differential.ssc`)

- 바깥 포트 (D, S1, S2) (, H). 안쪽 마디 C (운반대), P (유성).
- 하위 부품 (이 순서, 하위 이름):
  1. `left_bevel`: `SunPlanetBevel(; ratio=1, orientation=:left, friction_model, efficiency=η[1], power_threshold_W=p_th[1], viscous = 2 μ[1], 표 = 첫째 효율표)` (C, P, S1).
  2. `right_bevel`: `SunPlanetBevel(; ratio=1, orientation=:right)` (C, P, S2). 마찰 없음, 점성 0.
  3. `carrier_gear`: `SimpleGear(; ratio=cd, output_direction = (driveshaft_location == :left ? :opposite : :same), friction_model, efficiency=η[2], power_threshold_W = p_th[2]/cd, base_viscous = μ[2], follower_viscous = 0, 표 = 둘째 효율표)` (D, C).
  4. 관성 옵션이 켜지면 `inertia_C` (J_C + m_P r_S²), `inertia_P` (J_P), `inertia_S1` (J_sun), `inertia_S2` (J_sun), 이 순서 (시제품과 같다. 순서가 종속 상태 선택을 바꾸어 DF1 DOPRI5 rtol 1e-10 오차가 8.7e-11에서 6.6e-10으로 바뀐다. Codex 질문, 2026-12-12).
  5. `:temperature`이면 `thermal_mass`.
- 마찰 모델은 `left_bevel`과 `carrier_gear`에 같이 쓴다. `:temperature`이면 두 부품 모두 H를 쓴다 (`right_bevel`은 H가 없다).
- Simscape 소스는 열 질량을 부품마다 m/2로 둔다. 같은 H이므로 합 m 하나와 같다.
- `driveshaft_location`: Simscape `rotation_direction = −3 + 2 driveshaft_location` (left 1 → −1 opposite, right 2 → +1 same).
- Simscape Sun-Planet Bevel은 ratio 1과 0.5를 받는다 (`notes.md` 4절). Nuri `SunPlanetBevel`도 ratio > 0이면 받는다.

## 표 구간 모드 (`:temperature`)

050의 `PlanetaryMesh`와 같다. 감시 함수 n개 (g_k = T_H − T_k, 방향 0), 모드 m = T 이하인 표 점의 수, 모드 안에서는 구간 직선을 늘림, `next_mode`, `settled_mode` (tol 1e-9 |T|)도 같다. η_d와 η_r 두 표는 같은 온도표와 같은 모드를 쓴다. 050의 함수를 공용으로 옮겨 쓰는 것을 권한다 (`PlanetaryMesh`의 결과를 비트 단위로 바꾸지 않는 조건).

## 단위 테스트 (`packages/NuriNetwork/test/gear_losses.jl`, `runtests.jl`에 더한다)

풀이는 따로 적지 않으면 DOPRI5 rtol 1e-10, atol 1e-13이다.

1. 합성 부품 펼침: 하위 이름과 순서가 위 "합성 블록"과 "구현할 것" 4와 같다. 예: `Differential(; inertia=true, friction_model=:temperature)`를 "df"로 더하면 "df/left_bevel", "df/right_bevel", "df/carrier_gear", "df/inertia_C", "df/inertia_P", "df/inertia_S1", "df/inertia_S2", "df/thermal_mass"이고 안쪽 마디는 "df/C", "df/P"다. `ThermalGear(WormGear(; friction_model=:temperature))`를 "wg"로 더하면 "wg/gear", "wg/thermal_mass". `HarmonicDrive` 링 고정·회전 각각. 바깥 포트 수: `:temperature`가 아니면 H가 없다.
2. 원자성 (046, 050과 같은 방식): `Differential`에 마디 수가 틀림, 분야가 틀린 마디 (H 자리에 회전 마디), 이미 있는 이름 "df/right_bevel". 오류가 나고 회로망의 부품 수, 마디 수, 이름이 바뀌지 않는다.
3. 검사 오류 (`ArgumentError`): 위 "검사"의 항목마다 하나씩. 최소한: `WormGear` ratio 0.5, efficiency_wg 0, efficiency_gw 1 (efficiency_wg 0.7), lead_angle_deg 90, friction_coefficient 0; `Leadscrew` lead_m −0.01; `CycloidalDrive` ring_teeth = cycloid_teeth, efficiency_fb 0; `SimpleGear` efficiency 0, 1.2, power_threshold_W 0; `SunPlanetBevel` ratio 0; `SunPlanetWormGear` ratio 0.5; 표의 효율 0, 온도표 [280, 300, 300]; `HarmonicDrive` circular 100 = flexspline 100, 링 회전 circular 210 (flexspline 100); `Differential` efficiency 길이 1; `ThermalGear(WormGear())` (`:none`). 오류가 아닌 것: `WormGear(; parameterization=:efficiencies, efficiency_wg=0.7, efficiency_gw=-1.5)`, `SimpleGear(; efficiency=1)`.
4. 정적 흐름 (`static.jl`, 기대값은 BigFloat Newton 직접 풀이). 회로망: 블록 표의 전달 포트 j는 자유 마디이고 흐름 원천 (`ControlledTorqueSource` 또는 `ControlledForceSource`, 마디 − 기준, 입력 1)을 단다. 다른 포트 i마다 속도 원천 (`ControlledAngularVelocitySource` 또는 `ControlledVelocitySource`, n_i − 기준, 입력 = 아래 속도)과 센서 (`TorqueSensor` 또는 `ForceSensor`, n_i − 포트 i)를 둔다. 입력 순서: 속도 원천 (포트 순서) → 흐름 원천. `friction_model=:constant`. t = 0.1 s의 센서 출력 (포트 순서, j 제외)이 기대값과 1e-12 · max(1, |기대값|) 안이다.

   | 부품 (매개변수) | 속도 입력 | 센서 기대값 |
   |---|---|---|
   | `SimpleGear` g 2, opposite, η 0.9, p_th 0.5, μ (0.1, 0.2) | ω_B 2 | 0.866666666581704 |
   | 같은 부품 | ω_B −2 | 0.16000067915787178 |
   | `RackAndPinion` r 0.05, negative, η 0.85, p_th 0.3, μ_P 0.01, μ_R 0.5 | ω_P 3 | 0.093080449507208 |
   | `WormGear` R 10, left, geometry (17.5°, 20°, 0.08), p_th 0.5, μ (0.01, 0.05) | ω_G 0.5 | 14.086178950005026 |
   | 같은 부품 | ω_G −0.5 | 7.459942735247695 |
   | `WormGear` R 8, right, efficiencies η_WG 0.7, η_GW −0.2, p_th 0.5 | ω_G 0.5 | −5.6 |
   | 같은 부품 | ω_G 0.01 | −7.580625516753174 |
   | `Leadscrew` ℓ 0.01, right, geometry (14.5°, 15°, 0.08), p_th 0.5, μ 0.001 | v_N 0.02 | −463.6900165759036 |
   | `CycloidalDrive` 20/24, η_BF 0.9, η_FB 0.3, p_th 0.5 | ω_B 3 | 0.6666666666666439 |
   | 같은 부품 | ω_B 0.3 | 0.5738268289667475 |
   | `CycloidalDrive` 같은 값, 링 회전 | ω_B 3, ω_R 0.4 | 0.6666666666666439, −1.6666666666666439 |
   | `SunPlanetBevel` g 1.5, right, η 0.9, p_th 0.5, μ 0.01 | ω_C 0.3, ω_S 2 | −0.7577407404319209, 0.7577407404319209 |
   | `SunPlanetWormGear` R 10, right, efficiencies η_WG 0.8, η_GW 0.5, p_th 0.5, μ (0.01, 0.005) | ω_C 0.3, ω_S 1.2 | 7.2755, −7.2755 |

   자유 포트 속도 (운동 센서로 확인, 1e-12 안): −1, 1, −0.15, −5, 5, 4, 0.08, 12.566370614359172 (= 2π · 2), −0.6, −0.06, −0.12, −1.1333333333333333, 9. (시제품 회로망과 직접 풀이의 차이: 최대 5.7e-14 (Leadscrew, 상대 1.2e-16).)
5. 동력 보존: 4번 회로망에서 `friction_model=:none`, 점성 0이면 센서 흐름 × 속도의 합 (자유 포트는 1 × 그 속도)이 1e-12 · max(1, 각 항 크기) 안이다. 부품 7개 모두 (링 회전 Cycloidal 포함. 손실이 없으면 Q 식과 관계없다).
6. Jacobian: 부품 7개 (Cycloidal 두 가지) × friction_model 셋 (`:temperature`는 표 [280, 300, 320], 효율표 둘이면 [0.95, 0.9, 0.85]와 [0.6, 0.5, 0.4], 모드 1과 2). 점성은 0이 아닌 값. 점마다 해석 Jacobian과 중앙 차분 (간격 1e-6)의 차이 ≤ 1e-6 · max(1, |원소|). 점: x > 0인 점, x < 0인 점, |x| ≈ 0.3인 점. 차분 도우미는 050 테스트와 같은 방식.
7. 표 구간 모드: 050 테스트 7의 표를 `WormGear(; friction_model=:temperature, temperature_table_K=[280, 300, 320])`로 다시 확인한다. 모드 1, T = 310에서 η_GW = 0.95 − 0.0025 · 30 = 0.875 (효율표 [0.95, 0.9, 0.85]), η_WG도 같은 모드의 직선.
8. 기하 효율 (`WormGear(; parameterization=:geometry)`의 η_WG, η_GW, 1e-15 안): (17.5°, 20°, 0.08) → 0.7878887089734415, 0.746736816118555; (17.5°, 5°, 0.1) → 0.4506882661650323, 0 (식 값 −0.19667013224229588을 자름); (17.5°, 87°, 0.08) → −0.5979416015458224 (자르지 않음), 0.3828406214877196. `Leadscrew` (14.5°, 15°, 0.08) → η_SN 0.7473774034446625, η_NS 0.6766316581697848. 효율을 직접 주면 음수 η_GW −0.3을 그대로 쓴다. 이 값을 읽는 방법은 구현이 정한다 (내부 함수 직접 호출 가능).
9. 손 조립과 같음: 합성 부품을 쓰는 시험 모델 (`ThermalGear`, `HarmonicDrive`, `Differential`)을 하위 부품과 안쪽 마디를 같은 순서로 직접 더한 회로망으로 DOPRI5 rtol 1e-8 (atol 1e-11)과 NDF rtol 1e-8로 풀면 시각, 출력, 사건 목록이 `==`로 같다.
10. 시험 모델 (DOPRI5 rtol 1e-10): 기준해 상대 오차 ≤ B1 한계, 사건 수 = B3 값.
11. 희소·조밀 (`linear_solver=:sparse`와 `:dense`, DOPRI5 rtol 1e-10): 모든 시험 모델의 출력 차이 ≤ 1e-10 · max(1, 최대 크기), 사건 수 같음.
12. 할당: 부품 7개 × friction_model 셋의 `evaluate!` 한 번이 함수 안에서, 한 번 부른 뒤 `@allocated == 0`이다 (`LocalView`, `NetworkPoint`, 조밀 행렬로 직접 부른다. 기존 `SimpleGear`, `RackAndPinion`, `PlanetaryMesh`는 지금 0이다).
13. CLI: 예제 (WG1)가 fixture WG1 (DOPRI5 rtol 1e-8, atol 1e-11)과 `==`. CLI 키가 API 부품과 같은 결과를 낸다 (사례 글로, DOPRI5 rtol 1e-8): RP1 (`rack_and_pinion`, `friction_model = "thermal"`, `thermal_mass`, `temperature` → `ThermalGear`), LS1, CD2 (`model_ring_rotation = true`), HD4 (`model_circular_spline_rotation = true`, `model_inertia = true`와 관성 키), DF2. 오류: `friction_model = "viscous"` (worm_gear), `friction_model = "loadDependent"` (simple_gear), `model_ring_rotation = 1` (Bool 아님).

## 벤치마크 (`benchmarks/bench_gears.jl`, `run.jl`이 자동으로 찾는다)

줄 `GEARS <모델> <방법> rtol=<값> reference=<상대 오차> simscape=<상대 차이> events=<사건 수>`.

| 검사 | 판정 |
|---|---|
| B1 기준해 | 16개 모델 × DOPRI5, BDF, NDF × rtol 1e-6, 1e-8, 1e-10 (atol 1e-3 rtol). 상대 오차 ≤ 아래 표 |
| B2 Simscape | rtol 1e-10 결과와 Simscape CSV의 상대 차이 ≤ 아래 표 |
| B3 사건 수 | rtol 1e-10, 세 방법: RP1 5, LS1 1, CD2 3, HD2 10, DF2 2, 나머지 0 |

상대 오차는 열마다 max |차이| / max(1, 열 최대 크기)의 최대다 (`cmp.jl`의 `rel`).

B1 한계 (시제품 측정의 3배를 유효 숫자 1개로 올림. 칸마다 rtol 1e-6, 1e-8, 1e-10):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| SG1 | 7e-5, 4e-7, 2e-9 | 9e-6, 3e-7, 5e-9 | 9e-6, 3e-7, 6e-9 |
| RP1 | 7e-5, 2e-6, 2e-9 | 8e-6, 2e-7, 4e-9 | 5e-6, 2e-7, 4e-9 |
| RP2 | 2e-6, 2e-8, 2e-10 | 2e-5, 3e-7, 6e-9 | 2e-5, 3e-7, 6e-9 |
| WG1 | 2e-4, 3e-7, 7e-10 | 7e-5, 2e-7, 3e-9 | 2e-5, 5e-7, 4e-9 |
| WG2 | 4e-6, 2e-7, 2e-10 | 9e-6, 3e-7, 6e-9 | 4e-5, 6e-7, 6e-9 |
| LS1 | 2e-7, 2e-8, 3e-10 | 1e-5, 3e-7, 5e-9 | 9e-6, 3e-7, 5e-9 |
| CD1 | 4e-4, 6e-8, 5e-10 | 9e-6, 2e-7, 3e-9 | 1e-5, 4e-7, 3e-9 |
| CD2 | 1e-4, 3e-6, 2e-9 | 2e-5, 3e-7, 6e-9 | 2e-5, 3e-7, 6e-9 |
| HD1 | 2e-6, 2e-8, 7e-11 | 2e-5, 4e-7, 1e-8 | 2e-5, 4e-7, 1e-8 |
| HD2 | 4e-6, 2e-8, 2e-10 | 8e-6, 2e-7, 4e-9 | 7e-6, 2e-7, 4e-9 |
| HD3 | 1e-6, 6e-9, 5e-11 | 4e-5, 9e-7, 2e-8 | 4e-5, 8e-7, 2e-8 |
| HD4 | 2e-6, 2e-8, 1e-10 | 2e-5, 3e-7, 8e-9 | 2e-5, 3e-7, 8e-9 |
| BV1 | 8e-5, 2e-7, 7e-10 | 2e-5, 4e-7, 7e-9 | 2e-5, 4e-7, 6e-9 |
| SW1 | 7e-6, 1e-8, 9e-11 | 4e-6, 9e-8, 2e-9 | 6e-6, 2e-7, 2e-9 |
| DF1 | 2e-4, 5e-7, 3e-10 | 4e-6, 1e-7, 3e-9 | 5e-6, 1e-7, 3e-9 |
| DF2 | 2e-4, 9e-7, 2e-9 | 2e-5, 2e-7, 4e-9 | 8e-6, 2e-7, 4e-9 |

시제품 측정 (`measure.jl`, 자동 절대 허용치 꺼짐):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| SG1 | 2.28e-05, 1.27e-07, 4.06e-10 | 2.85e-06, 7.23e-08, 1.50e-09 | 2.74e-06, 6.75e-08, 1.95e-09 |
| RP1 | 2.23e-05, 4.91e-07, 4.71e-10 | 2.54e-06, 4.29e-08, 1.05e-09 | 1.36e-06, 4.24e-08, 1.14e-09 |
| RP2 | 4.23e-07, 4.09e-09, 4.26e-11 | 4.11e-06, 8.53e-08, 1.94e-09 | 3.83e-06, 8.08e-08, 1.92e-09 |
| WG1 | 4.72e-05, 8.97e-08, 2.06e-10 | 2.23e-05, 4.84e-08, 9.52e-10 | 5.36e-06, 1.42e-07, 1.32e-09 |
| WG2 | 1.27e-06, 3.99e-08, 4.03e-11 | 2.98e-06, 8.99e-08, 1.98e-09 | 1.27e-05, 1.76e-07, 1.88e-09 |
| LS1 | 5.37e-08, 6.13e-09, 7.45e-11 | 3.24e-06, 6.70e-08, 1.51e-09 | 2.72e-06, 6.77e-08, 1.54e-09 |
| CD1 | 1.07e-04, 1.92e-08, 1.62e-10 | 2.82e-06, 4.15e-08, 8.38e-10 | 3.02e-06, 1.19e-07, 9.25e-10 |
| CD2 | 3.15e-05, 8.63e-07, 4.07e-10 | 6.18e-06, 8.76e-08, 1.86e-09 | 4.01e-06, 7.63e-08, 1.85e-09 |
| HD1 | 4.51e-07, 5.23e-09, 2.03e-11 | 6.45e-06, 1.09e-07, 3.30e-09 | 6.38e-06, 1.25e-07, 3.30e-09 |
| HD2 | 1.07e-06, 4.35e-09, 5.77e-11 | 2.35e-06, 4.26e-08, 1.01e-09 | 2.06e-06, 4.41e-08, 1.06e-09 |
| HD3 | 3.02e-07, 1.96e-09, 1.51e-11 | 1.13e-05, 2.71e-07, 5.55e-09 | 1.07e-05, 2.39e-07, 5.68e-09 |
| HD4 | 4.69e-07, 3.60e-09, 3.05e-11 | 3.99e-06, 9.27e-08, 2.39e-09 | 3.92e-06, 9.28e-08, 2.64e-09 |
| BV1 | 2.44e-05, 5.32e-08, 2.15e-10 | 4.25e-06, 1.09e-07, 2.03e-09 | 4.16e-06, 1.23e-07, 1.93e-09 |
| SW1 | 2.10e-06, 3.13e-09, 2.90e-11 | 1.24e-06, 2.68e-08, 6.45e-10 | 1.69e-06, 3.58e-08, 5.95e-10 |
| DF1 | 4.49e-05, 1.50e-07, 8.72e-11 | 1.20e-06, 3.26e-08, 7.74e-10 | 1.64e-06, 3.26e-08, 8.29e-10 |
| DF2 | 5.83e-05, 2.88e-07, 3.55e-10 | 4.58e-06, 6.27e-08, 1.14e-09 | 2.49e-06, 4.20e-08, 1.14e-09 |

B2 한계 (rtol 1e-10 측정 세 방법의 최대 × 3, 유효 숫자 1개로 올림. 모든 방법에 같은 한계):

| 모델 | 한계 | 측정 (DOPRI5, BDF, NDF) |
|---|---|---|
| SG1 | 6e-9 | 6.42e-10, 1.54e-09, 1.95e-09 |
| RP1 | 4e-9 | 5.78e-10, 1.06e-09, 1.11e-09 |
| RP2 | 6e-9 | 1.53e-09, 1.89e-09, 1.81e-09 |
| WG1 | 4e-9 | 4.21e-10, 1.03e-09, 1.31e-09 |
| WG2 | 6e-9 | 3.56e-10, 1.85e-09, 1.76e-09 |
| LS1 | 5e-9 | 1.77e-10, 1.52e-09, 1.55e-09 |
| CD1 | 4e-9 | 1.30e-09, 7.81e-10, 7.80e-10 |
| CD2 | 6e-9 | 5.22e-10, 1.90e-09, 1.89e-09 |
| HD1 | 1e-8 | 3.95e-10, 3.22e-09, 3.23e-09 |
| HD2 | 4e-9 | 4.49e-10, 1.02e-09, 1.07e-09 |
| HD3 | 2e-8 | 3.11e-10, 5.57e-09, 5.69e-09 |
| HD4 | 7e-9 | 4.23e-10, 2.02e-09, 2.22e-09 |
| BV1 | 6e-9 | 6.39e-10, 1.98e-09, 1.88e-09 |
| SW1 | 2e-9 | 3.69e-10, 5.47e-10, 5.03e-10 |
| DF1 | 3e-9 | 3.71e-10, 7.64e-10, 8.20e-10 |
| DF2 | 4e-9 | 4.34e-10, 1.17e-09, 1.13e-09 |

희소·조밀 (시제품, DOPRI5 rtol 1e-10): 16개 모델 모두 차이 0, 사건 수 같음.

## 속도 판정 (검수 에이전트, 시제품, 2026-12-12, 1회차, 13개 모델)

같은 정확도의 시간 비 (Nuri ÷ MATLAB, 점마다의 비, 중앙/최대). Nuri는 시제품 (`nuri_wp.jl`, 범용 배열 코드), MATLAB은 `simscape_gears_timing.m`이다. HD3, HD4, RP2는 측정 뒤에 더했다.

| 모델 | dopri5/ode45 | bdf/ode15s | ndf/ode15s |
|---|---|---|---|
| SG1 | 0.19 / 0.26 | 0.12 / 0.25 | 0.12 / 0.26 |
| RP1 | 0.43 / 0.65 | 0.32 / 0.53 | 0.31 / 0.56 |
| WG1 | 0.25 / 0.36 | 0.14 / 0.29 | 0.17 / 0.29 |
| WG2 | 0.31 / 0.49 | 0.17 / 0.32 | 0.18 / 0.32 |
| LS1 | 0.27 / 0.45 | 0.30 / 0.59 | 0.31 / 0.59 |
| CD1 | 0.45 / 0.62 | 0.22 / 0.38 | 0.22 / 0.36 |
| CD2 | 0.48 / 0.56 | 0.29 / 0.51 | 0.27 / 0.51 |
| HD1 | 0.12 / 0.21 | 0.11 / 0.23 | 0.12 / 0.23 |
| HD2 | 0.33 / 0.49 | 0.49 / 0.77 | 0.48 / 0.78 |
| BV1 | 0.25 / 0.41 | 0.12 / 0.29 | 0.11 / 0.29 |
| SW1 | 0.22 / 0.45 | 0.13 / 0.29 | 0.15 / 0.28 |
| DF1 | 0.62 / 0.78 | 0.45 / 0.77 | 0.45 / 0.79 |
| DF2 | 0.56 / 0.69 | 0.44 / 0.86 | 0.41 / 0.89 |

판정: 합격 (모든 쌍의 모든 점 ≤ 1). 시험 측정 최대 0.89 > 0.7이라서 검수 때 10회차로 잰다 (`docs/timing-method.md`의 표준 판정. 16개 모델 모두). 이 측정 중 MCP MATLAB 한 프로세스가 CPU 한 코어를 쓰고 있었다 (12코어 중 1).

## 허용 의존성

새 의존성 없음.

## 합격 기준

1. 단위 테스트 1~13, 벤치마크 B1~B3 통과.
2. 기존 벤치마크 줄과 기존 CLI 예제 출력 불변 (새 예제의 구조 줄 하나는 예외. 실행 시간 값은 문자 비교에서 뺀다). 특히 `:none`의 `SimpleGear`, `RackAndPinion`을 쓰는 줄 (`MECHANICAL`, `DOG_CLUTCH` 등)이 비트 단위로 같다.
3. 루트 `Pkg.test()` 통과.
4. `gears_work_precision.jl`이 CSV를 쓴다 (데이터 16 × 67 = 1072줄 + 머리줄 1 = 1073줄). 속도 판정은 검수 에이전트가 한다.

## 기존 테스트 변경

없음. `mechanisms.jl`의 `==` 비교, 생성자 검사, 정적 값 테스트는 그대로 통과해야 한다 (위 "`==` 비교").

## 범위 밖

- 부하 의존 효율 (Simple Gear, Harmonic Drive의 `loadDependent`, `temperatureLoad`), Simple Gear with Variable Efficiency, Simple Gear 백래시, Limited-Slip Differential, 고장 (fault): 051a 이후.

## 결정 이유

| 결정 | 이유 | 근거 |
|---|---|---|
| 모든 블록에 같은 정식화 (t_L, λ, 제약, 손실 식) | 블록마다 계수만 다르고 식의 모양이 같다 | 시제품 `MeshG` 하나로 16개 모델이 Simscape와 1.6e-9 안 |
| 블록마다 `evaluate!`를 스칼라로 쓴다 | 범용 배열 코드는 호출마다 할당한다. 050 `MeshP`는 스칼라였다 | 시제품 `MeshG`는 호출마다 배열 약 6개를 만든다 |
| 열 질량을 부품 밖 (`ThermalGear`, 합성 블록 안)에 둔다 | 050과 같은 이유 (종속 상태 처리의 선형 가정) | 050 ST1 |
| Simscape 블록 하나를 새 합성 부품 대신 `ThermalGear`로 감싼다 | `SimpleGear`, `RackAndPinion`은 `Component`로 남아야 한다 (기존 테스트가 `port_domains`와 `evaluate!`를 직접 부른다). 새 부품도 같은 방식이면 규칙이 하나다 | `mechanisms.jl` 41~97줄 |
| `:none`의 기존 식을 바꾸지 않는다 | 기존 벤치마크와 예제가 비트 단위로 같아야 한다 | `mechanical_fixtures.jl`, `dog_clutch_fixtures.jl`, 예제 `rack_and_pinion.toml` |
| 열 Q = (t_L − k_L λ) v_rel + 점성 열 | Simscape가 이 식을 쓴다. 링 회전 Cycloidal에서만 동력 합과 다르다 | CD2 끝 온도: 동력 합 381.0 K, Simscape 394.4 K, Q 식 2.9e-10 |
| Cycloidal 효율 배정을 문서가 아닌 시험으로 정한다 | 문서와 시험이 반대다 | CD1 8.1e-12 (시험 배정), 문서 배정은 크게 틀림 |
| 효율표 꺾임마다 감시 함수 | 050과 같은 이유 (DOPRI5의 오차 추정) | 050 PG3, RV2 |
