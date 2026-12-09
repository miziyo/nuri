# 050 — Simscape Driveline 유성 기어 (Sun-Planet, Ring-Planet, Planet-Planet, Planetary, Compound Planetary, Double-Pinion, Ravigneaux)

먼저 `AGENTS.md`, `ROADMAP.md`의 "2단계 작업" 표, `docs/simscape-coverage.md`(묶음 2), `docs/tasks/046-synchronizer.md`(합성 부품 `CompositeComponent`), `packages/NuriNetwork/src/gears.jl`(`SimpleGear`), `packages/NuriNetwork/src/thermal_elements.jl`(`ThermalMass`), `packages/NuriNetwork/src/dependent_states.jl`의 머리말을 읽는다. 참고: `prototypes/050-planetary-gears/notes.md`(시험 결과), `prototypes/050-planetary-gears/nuri_proto.jl`(맞물림 부품 `MeshP`, 모델 조립 `nuri_system`), `prototypes/050-planetary-gears/models.jl`(시험 모델 8개의 값과 조합 기어 분해), `prototypes/050-planetary-gears/reference.jl`(독립 기준해), `prototypes/050-planetary-gears/measure.jl`(오차 측정), `prototypes/050-planetary-gears/static.jl`(단위 테스트 4의 기대값), `prototypes/050-planetary-gears/diag/`(속도 진단), `prototypes/050-planetary-gears/nuri_wp.jl`(속도 시험), `benchmarks/matlab/simscape_planetary.m`(Simscape 시험 모델), `benchmarks/matlab/simscape_planetary_timing.m`(Simscape 속도 측정). 시제품은 코드 규칙을 따르지 않는다 (`P`가 붙은 이름, 한 줄 여러 문장, 짧은 이름). 동작은 이 명세의 글을 따른다. 이 명세에 쓰지 않은 017b~049의 규칙은 그대로 둔다.

## 목표

1. 유성 맞물림 부품 `PlanetaryMesh` 하나 (Sun-Planet, Ring-Planet, Planet-Planet 세 종류)와 Simscape 블록 7개를 합성 부품으로 더한다.
2. 시험 모델 8개를 독립 기준해와 Simscape에 비교하고, 같은 정확도의 속도를 Simscape와 비교한다.

## 배경

### 맞물림 법칙 (Simscape 시험과 소스로 확인, `notes.md` 2절)

부품마다 회전 포트 셋 C, X, Y가 있다. 흐름 t_C, t_X, t_Y [N·m]는 마디에서 부품으로 들어가는 토크다 (Nuri `add_flow!`, Simscape branch `t : X.t -> *`와 같은 부호). 모든 종류에서 t_C = −t_X − t_Y다.

| 종류 (`kind`) | 포트 (C, X, Y) | 비 g [1] | 운동학 제약 | 손실 식 | 손실 쪽 (토크 t_L, 상대 속도 w) | 점성 마디 |
|---|---|---|---|---|---|---|
| `:sun_planet` | C, P, S | N_P/N_S | ω_S + g ω_P − (1 + g) ω_C = 0 | t_S = t_P/g + Trq | (t_S, ω_S − ω_C) | S–C |
| `:ring_planet` | C, P, R | N_R/N_P | g ω_R − ω_P − (g − 1) ω_C = 0 | t_P = −t_R/g + Trq | (t_P, ω_P − ω_C) | P–C |
| `:planet_planet` | C, Po, Pi | N_Po/N_Pi | ω_Po + ω_Pi/g − (1 + g)/g ω_C = 0 | t_Pi = t_Po/g + Trq | (t_Pi, ω_Pi − ω_C) | Pi–C |

- 손실 토크 (Simscape `planet_planet.ssc` 원문): Trq(t_L, w) = t_L/(2η) ((1 − η²) tanh(4 t_L w/p_th) + 2η − η² − 1). η는 효율 [1], p_th는 동력 문턱 [W]. 모드가 없는 매끄러운 식이다. t_L이 식 안에 있어서 내부 미지수의 비선형 대수식이다.
- 점성: 점성 마디 A와 C 사이에 τ = μ (ω_A − ω_C) [N·m]. A에서 부품으로 +τ, C에서 −τ가 들어간다. 마찰 모델과 관계없이 있다 (μ = 0이면 없음).
- 마찰 모델 `friction_model`: `:none` (Trq = 0), `:constant` (일정 η), `:temperature` (η = 온도표 선형 보간, 표 밖은 끝값. 온도는 열 포트 H의 온도).
- 동력 보존 확인: 마찰 없음, ω_C = 0에서 t_S ω_S + t_P ω_P = 0이다. 조사 첫 기록의 Sun-Planet 식 t_S = −t_P/g는 틀렸다 (`notes.md` 2절 고침). 위 표가 맞다 (시험 모델 8개의 Simscape 비교 3e-10~5.9e-10).
- Jacobian (시제품 `loss_parts`): x = 4 t_L w/p_th, k = ((1 − η²) tanh x + 2η − η² − 1)/(2η), k_x = (1 − η²)/(2η) sech² x.
  ∂Trq/∂t_L = k + t_L k_x 4w/p_th, ∂Trq/∂w = t_L k_x 4 t_L/p_th, ∂Trq/∂η = t_L (tanh x (−1/(2η²) − 1/2) − 1/2 + 1/(2η²)), dη/dT = 표 구간의 기울기 (표 밖 0).

### 열 처리 구조 (`:temperature`)

- 맞물림 부품은 열 질량을 갖지 않는다. 네 번째 포트 H (열)의 온도 T_H로 η를 정하고, 손실 열 Q = Trq · w + μ w² [W]를 H로 내보낸다 (H에서 부품으로 들어가는 흐름은 −Q). 상태가 없다. 감시 함수는 효율표의 점마다 하나다 (아래 "표 구간 모드").
- 열 질량은 합성 부품 안의 `ThermalMass`가 맡는다 (capacity = `thermal_mass_J_K`, 처음 온도 `initial_temperature_K`). Simscape는 부품마다 열 질량을 두고 같은 H에 잇는다. 같은 마디의 열 질량 합은 한 열 질량과 같다.
- 이유: 종속 상태 처리 (`dependent_states.jl`)는 상태 미분이 대수 미지수에 선형 (ẋ = D z + d)이라고 가정한다. 손실 열은 z에 비선형이라서 열 질량 상태의 미분에 넣으면 그 가정이 깨진다. 여러 기어의 H를 한 마디에 이으면 열 질량 상태가 종속이 된다 (ST1). 시제품은 이 구조로 ST1을 기준해와 1.7e-9 (DOPRI5 rtol 1e-10, 최대는 t = 2.1 s 한 기록)까지 맞춘다.

### 합성 부품 (Simscape 블록)

모두 `CompositeComponent`다 (046). 하위 부품은 `PlanetaryMesh`, 관성 옵션의 `Inertia`, 온도 의존 모델의 `ThermalMass`다. 열 포트 H는 `friction_model = :temperature`일 때만 있고 마지막 포트다.

| 블록 | 바깥 포트 | 하위 맞물림 (kind, 비, 포트) | 효율·문턱·점성 순서 | 열 질량 |
|---|---|---|---|---|
| `SunPlanet` | C, P, S (, H) | sun_planet (g, C, P, S) | 하나 | m |
| `RingPlanet` | C, P, R (, H) | ring_planet (g, C, P, R) | 하나 | m |
| `PlanetPlanet` | C, Po, Pi (, H) | planet_planet (g, C, Po, Pi) | 하나 | m |
| `PlanetaryGear` | C, R, S (, H) | sun_planet ((rs − 1)/2, C, P, S), ring_planet (2 rs/(rs − 1), C, P, R) | [SP, RP] | m |
| `CompoundPlanetaryGear` | C, R, S (, H) | sun_planet (ps, C, P, S), ring_planet (rp, C, P, R) | [SP, RP] | m |
| `DoublePinionPlanetaryGear` | C, S, R (, H) | sun_planet (g_sp = (rs − 1)/(2 (1 + popi)), C, Pi, S), ring_planet (rs/(popi g_sp), C, Po, R), planet_planet (popi, C, Po, Pi) | [SP, RP, PP] | m |
| `RavigneauxGear` | SL, C, SS, R (, H) | sun_planet ((rsl − 1)/2, C, Po, SL), sun_planet ((rss/rsl − 1)/2, C, Pi, SS), ring_planet (2 rsl/(rsl − 1), C, Po, R), planet_planet (rss (rsl − 1)/(rss − rsl), C, Po, Pi) | [큰 해 SP, 작은 해 SP, RP, PP] | m |

- P, Pi, Po는 안쪽 마디다. Simscape 소스 (`planetary_gear.ssc`, `compound_planetary_gear.ssc`, `ravigneaux_gear.ssc`)는 부품마다 열 질량 m/n을 두지만 같은 H에 이어서 합이 m이다. Nuri는 `ThermalMass` 하나 (m)를 둔다.
- Double-Pinion은 소스가 암호화되어 있다. 포트, 분해, 순서, 관성 식을 시험으로 정했다 (`notes.md` 4절, 블록과 부품 조립의 토크 차이 1.5e-14~1.8e-13).
- 관성 옵션 (`inertia = true`, Simscape `model_inertia`): 바깥 포트와 안쪽 마디에 `Inertia`를 단다.
  - Planetary, Compound: 해 J_S (S), 링 J_R (R), 운반대 J_C + m_P r_C² (C), 유성 J_P (P).
  - Double-Pinion: 해 J_S, 링 J_R, 운반대 J_C + m_Pi (r_S + r_Pi)² + m_Po (r_S + 2 r_Pi + r_Po)², 안쪽 유성 J_Pi (Pi), 바깥 유성 J_Po (Po).
  - Ravigneaux: 작은 해 J_SS, 큰 해 J_SL, 링 J_R, 운반대 J_C + m_Pi r_ic² + m_Po r_oc², 안쪽 유성 J_Pi (Pi), 바깥 유성 J_Po (Po).
  - 관성의 처음 속도는 0이다 (Simscape `w.priority = none`. 회로망의 처음값 규칙을 따른다).

### 시험 모델 (`models.jl`, `simscape_planetary.m`, 2026-12-08, Simscape ode15s RelTol 1e-10, AbsTol 1e-12)

바깥 포트마다 관성 J (처음 속도 0), 기준으로 가는 점성 감쇠 b, 토크 τ = bias + amp sin(w t)를 둔다. 4 s, 기록 201개. 온도 의존 모델은 H → 열저항 2 K/W → 온도 원천 295 K이고, H의 온도를 함께 출력한다.

| 모델 | 블록과 매개변수 | 바깥 포트 (J, b, bias, amp, w) |
|---|---|---|
| PG1 | Planetary rs 2.5, 마찰 없음, μ [0.01, 0.005], 관성 (J_S 0.002, J_R 0.01, J_C 0.005, r_C 0.03, J_P 1e-4, m_P 0.2) | S (0.01, 0, 0, 2, 3), C (0.05, 0.2, 0, 0, 0), R (0.02, 0.1, −0.5, 0, 0) |
| PG2 | Planetary rs 2.5, 일정 η [0.9, 0.95], p_th [0.001, 0.001], μ 0 | S (0.01, 0, 0, 2, 3), C (0.05, 0.2, 0, 0, 0), R (0.02, 0.1, −0.5, 0.3, 2) |
| PG3 | Planetary rs 2.5, 온도표 [280, 300, 320, 340] K, η_SP [0.95, 0.9, 0.85, 0.8], η_RP [0.97, 0.94, 0.9, 0.85], p_th 0.5, μ [0.01, 0.005], m 2 J/K, T₀ 299 K | S (0.01, 0, 0, 5, 3), C (0.05, 0.5, 0, 0, 0), R (0.02, 0.3, −1, 0, 0) |
| CP1 | Compound ps 1.5, rp 2.5, 일정 η [0.92, 0.96], p_th 0.5, μ [0.01, 0.02], 관성 (0.002, 0.01, 0.005, r_C 0.04, J_P 2e-4, m_P 0.3) | S (0.01, 0, 0, 2, 2.5), C (0.05, 0.2, 0, 0, 0), R (0.02, 0.1, −0.5, 0.3, 4) |
| DP1 | Double-Pinion rs 3, popi 1.2, 일정 η [0.95, 0.93, 0.97], p_th 0.5, μ [0.01, 0.02, 0.005], 관성 (J_S 0.002, r_S 0.03, J_R 0.01, J_C 0.005, J_Pi 1e-4, m_Pi 0.1, r_Pi 0.015, J_Po 2e-4, m_Po 0.15, r_Po 0.02) | C (0.05, 0.2, 0, 0, 0), S (0.01, 0, 0, 2, 3), R (0.02, 0.1, −0.5, 0, 0) |
| RV1 | Ravigneaux rsl 2.2, rss 2.8, 일정 η [0.95, 0.96, 0.93, 0.97], p_th 0.5, μ [0.01, 0.005, 0.008, 0.003], 관성 (J_SS 0.002, J_SL 0.003, J_R 0.01, J_C 0.005, r_ic 0.03, r_oc 0.045, J_Pi 1e-4, m_Pi 0.1, J_Po 2e-4, m_Po 0.15) | SL (0.01, 0, 0, 2, 3), C (0.05, 0.2, 0, 0, 0), SS (0.01, 0, 0.5, 1, 2), R (0.02, 0.1, −0.5, 0, 0) |
| RV2 | Ravigneaux rsl 2.2, rss 2.8, 온도표 위와 같음, η [0.95, 0.9, 0.85, 0.8], [0.96, 0.92, 0.88, 0.84], [0.97, 0.94, 0.9, 0.85], [0.98, 0.95, 0.92, 0.9], p_th 0.5, μ RV1과 같음, m 4 J/K, T₀ 299 K | SL (0.01, 0, 0, 5, 3), C (0.05, 0.5, 0, 0, 0), SS (0.01, 0, 1, 2.5, 2), R (0.02, 0.3, −1, 0, 0) |
| ST1 | `SunPlanet` (g 0.6, η표 [0.95, 0.9, 0.85, 0.8], μ 0.01, m 1), `PlanetPlanet` (g 1.3, η표 [0.98, 0.95, 0.92, 0.9], μ 0.02, m 1.5), `RingPlanet` (g 4, η표 [0.97, 0.94, 0.9, 0.85], μ 0.005, m 2), 모두 온도 의존, 온도표 위와 같음, p_th 0.5, T₀ 299 K, H 공유. 마디: S, C (공유), Pi (SP.P = PP.Pi, 관성 1e-4), Po (PP.Po = RP.P, 관성 2e-4), R | S (0.01, 0, 0, 4, 3), C (0.05, 0.5, 0, 0, 0), R (0.02, 0.3, −1, 0, 0) |

- 출력: 바깥 포트의 각속도 (위 표 순서), 온도 의존 모델은 끝에 T_H [K]. fixture는 운동 센서의 각속도 행과 온도 센서 행을 고른다 (시제품 `nuri_columns`).
- 기준해 (`reference.jl`): 모든 마디의 ω와 T를 상태로 두는 줄인 상미분방정식이다. 우변마다 가속도와 맞물림 토크를 Newton으로 구하고, NuriODE DOPRI5 rtol 1e-13 (atol 1e-15)으로 적분한다. 기록 간격마다 다시 시작하고, 온도가 효율표의 점을 지나는 시각을 이분법으로 찾아 다시 시작한다. 기준해 자체 오차 (rtol 1e-12 해와 비교): 최대 1.4e-12 (PG3).
- Simscape 대 기준해: PG1 3.5e-10, PG2 4.1e-10, PG3 3.1e-10, CP1 3.0e-10, DP1 4.1e-10, RV1 4.9e-10, RV2 3.6e-10, ST1 5.9e-10.
- 파일: `benchmarks/data/planetary_reference_<이름>.csv`, `benchmarks/data/simscape_planetary_<이름>.csv`. 열: `t_s`, `w_<포트>`..., (`temperature_k`).

## 구현할 것

1. 새 파일 `packages/NuriNetwork/src/planetary_mesh.jl`: `PlanetaryMesh` (`Component`). 내보낸다.
   - 생성자: `PlanetaryMesh(; kind, ratio, friction_model=:none, efficiency=0.98, power_threshold_W=0.001, viscous_N_m_s_rad=0, temperature_table_K=[280, 300, 320], efficiency_table=[0.95, 0.9, 0.85])`. `kind`는 위 표의 셋 중 하나.
   - 포트: (C, X, Y) 회전 셋, `:temperature`이면 넷째 포트 H (열). 내부 미지수 2개 (t_X, t_Y), 내부 식 2개 (운동학 제약, 손실 식). 상태, 입력, 출력 0. 감시 함수는 `:temperature`일 때 표 점 수만큼, 아니면 0 (아래 "표 구간 모드"). `is_linear`는 `:none`일 때만 true.
   - 식은 위 "맞물림 법칙"과 "열 처리 구조"를 따른다. Jacobian은 위 해석식으로 채운다. `:none`이면 Trq와 그 미분을 계산하지 않는다 (0).
   - 검사 (`ArgumentError`, 모두 유한): kind는 셋 중 하나, friction_model은 셋 중 하나. ratio > 0, `:ring_planet`은 ratio > 1. 0 < efficiency ≤ 1, power_threshold_W > 0, viscous ≥ 0. 표: 길이 2 이상, 두 표 길이 같음, 온도 > 0이고 엄격히 증가, 0 < 효율 ≤ 1. 표와 efficiency, power_threshold_W는 쓰지 않는 마찰 모델에서도 검사한다 (Simscape는 쓰는 모델에서만 검사하지만, 기본값이 모두 맞아서 차이가 없다. 단순하게 한다).
2. 새 파일 `packages/NuriNetwork/src/planetary_gears.jl`: 합성 부품 7개 (`CompositeComponent`). 내보낸다.
   - `SunPlanet`, `RingPlanet`, `PlanetPlanet`: `PlanetaryMesh`와 같은 키워드에 `thermal_mass_J_K=50`, `initial_temperature_K=300`을 더한다. `ratio` 기본값은 아래 표.
   - `PlanetaryGear(; ring_sun_ratio=2, ...)`, `CompoundPlanetaryGear(; ring_planet_ratio=2, planet_sun_ratio=1, ...)`, `DoublePinionPlanetaryGear(; ring_sun_ratio=2, outer_inner_planet_ratio=1, ...)`, `RavigneauxGear(; ring_large_sun_ratio=2, ring_small_sun_ratio=3, ...)`.
   - 벡터 키워드 (순서는 위 합성 부품 표): `efficiency`, `power_threshold_W`, `viscous_N_m_s_rad`. 표 키워드: `temperature_table_K` (공통), 맞물림마다 효율표 (`sun_planet_efficiency_table`, `ring_planet_efficiency_table`, `planet_planet_efficiency_table`, Ravigneaux는 `large_sun_planet_efficiency_table`, `small_sun_planet_efficiency_table`). 열: `thermal_mass_J_K=50`, `initial_temperature_K=300`. 관성: `inertia=false`와 아래 표의 관성 키워드.
   - 기본값은 Simscape 블록 기본값이다 (아래 "Simscape 기본값" 표).
   - 검사: 하위 부품 검사에 더해 rs > 1 (Planetary, Double-Pinion), rsl > 1, rss > rsl (Ravigneaux), outer_inner_planet_ratio > 0, 벡터 길이가 맞물림 수와 같음, `thermal_mass_J_K > 0`, `initial_temperature_K > 0`. 관성 옵션이 켜지면 관성, 질량, 반지름 > 0, Ravigneaux는 r_oc > r_ic.
   - `composite_parts` 순서 (회로망 출력과 결과 순서를 정한다): 맞물림 (위 합성 부품 표 순서) → 관성 (아래 관성 표 순서, 옵션이 켜질 때) → `ThermalMass` (`:temperature`일 때). 하위 이름 끝: 맞물림 `sun_planet`, `ring_planet`, `planet_planet` (Ravigneaux는 `large_sun_planet`, `small_sun_planet`, ...), 관성 `inertia_<마디>`, 열 질량 `thermal_mass`.
   - `ThermalMass`는 `ThermalMass(; mass_kg=thermal_mass_J_K, specific_heat_J_kg_K=1, initial_temperature_K)`로 만든다 (capacity = m [J/K]).
3. CLI (`network_case.jl`): 타입 `sun_planet`, `ring_planet`, `planet_planet`, `planetary_gear`, `compound_planetary_gear`, `double_pinion_planetary_gear`, `ravigneaux_gear`. 키는 Simscape 매개변수 이름이다 (아래 "Simscape 기본값" 표의 왼쪽 열). `friction_model` 값은 Simscape 열거형 이름 (검수 에이전트가 아래 표에 적음)을 `:none`, `:constant`, `:temperature`로 옮긴다 (`HARD_STOP_MODELS`와 같은 방식). 부품 블록의 처음 온도 키는 `temperature`, 합성 기어는 `T_init`다. `model_inertia`는 논리값이다.
4. 예제 `examples/system/planetary_gear.toml`: 모델 **PG3** (블록 `sine_wave` 둘 → `physical_network`, 열 회로망 포함), method = "dopri5", rtol 1e-8, atol 1e-11, t_end = 4, n_steps = 200. 예제를 모두 도는 기존 검사 세 개를 확인한다: `bench_system_speed.jl` 이름 목록에 `planetary_gear`, `system_speed.jl`의 "희소와 밀집 BDF 끝 값", `sparse_network.jl`.
5. 공용 파일 `benchmarks/planetary_fixtures.jl`: 모델 8개 (패키지 합성 부품을 쓴다. ST1은 `SunPlanet`, `PlanetPlanet`, `RingPlanet`과 관성 `Inertia` 둘), 출력 행 선택, 기준·Simscape CSV 읽기, 상대 오차. 회로망의 부품 추가 순서는 시제품 `nuri_system`과 같다 (운동 센서 → 기어 → 바깥 관성, 감쇠, 토크 원천 → 열저항, 온도 원천, 온도 센서). 시제품의 기어 안 관성 `gj_*`와 `heat*`는 합성 부품 안으로 들어간다.
6. 속도 측정 `benchmarks/compare/planetary_work_precision.jl` (시제품 `nuri_wp.jl`과 같은 정의): 문제 8개, dopri5 m = 4, 6, ..., 48, bdf·ndf m = 4, 6, ..., 46. CSV 8 × 67 + 1 = 537줄 (머리줄 포함).
7. `alternating_timing.jl`의 `MEASUREMENTS`에 `"planetary"`: MATLAB 함수 `simscape_planetary_timing`, 쌍 셋, 보고만 할 쌍 없음. 사용법 주석의 이름 목록도 고친다.

### Simscape 기본값 (R2026a `sdl_lib`, 검수 에이전트 확인)

`friction_model` 열거형 `sdl.enum.gear_friction`: `none` (1), `constant` (2), `thermal` (3). CLI는 `none`, `constant`, `thermal`을 `:none`, `:constant`, `:temperature`로 옮긴다.

부품 블록 (`SunPlanet`, `RingPlanet`, `PlanetPlanet`, CLI 키는 셋이 같다):

| CLI 키 (Simscape) | Nuri 키워드 | 기본값 |
|---|---|---|
| `ratio` | `ratio` | 2 |
| `friction_model` | `friction_model` | `none` |
| `efficiency` | `efficiency` | 0.98 |
| `temperature_TLU` | `temperature_table_K` | [280, 300, 320] |
| `efficiency_TLU` | `efficiency_table` | [0.95, 0.9, 0.85] |
| `pwr_thr` | `power_threshold_W` | 0.001 |
| `mu_visc` | `viscous_N_m_s_rad` | 0 |
| `thermal_mass` | `thermal_mass_J_K` | 50 |
| `temperature` | `initial_temperature_K` | 300 |

조합 기어 (공통 키: `friction_model`, `efficiency`, `temperature_TLU` → `temperature_table_K`, `pwr_thr`, `mu_visc`, `model_inertia` → `inertia`, `thermal_mass`, `T_init` → `initial_temperature_K`):

| 블록 | 비 (CLI 키 → Nuri, 기본값) | `efficiency`, `pwr_thr`, `mu_visc` 기본값 | 효율표 (CLI 키 → Nuri, 기본값) |
|---|---|---|---|
| `PlanetaryGear` | `rs_ratio` → `ring_sun_ratio` 2 | [0.96, 0.98], [0.001, 0.001], [0, 0] | `efficiency_sp_TLU` → `sun_planet_efficiency_table` [0.95, 0.9, 0.85], `efficiency_rp_TLU` → `ring_planet_efficiency_table` [0.95, 0.9, 0.85] |
| `CompoundPlanetaryGear` | `rp_ratio` → `ring_planet_ratio` 2, `ps_ratio` → `planet_sun_ratio` 1 | Planetary와 같음 | Planetary와 같음 |
| `DoublePinionPlanetaryGear` | `rs_ratio` → `ring_sun_ratio` 2, `popi_ratio` → `outer_inner_planet_ratio` 1 | [0.98, 0.98, 0.99], 0.001 셋, 0 셋 | sp [0.75, 0.65, 0.6], rp [0.5, 0.45, 0.4], `efficiency_pp_TLU` → `planet_planet_efficiency_table` [0.5, 0.45, 0.4] |
| `RavigneauxGear` | `rsl_ratio` → `ring_large_sun_ratio` 2, `rss_ratio` → `ring_small_sun_ratio` 3 | [0.98, 0.98, 0.98, 0.99], 0.001 넷, 0 넷 | `efficiency_lsp_TLU` → `large_sun_planet_efficiency_table`, `efficiency_ssp_TLU` → `small_sun_planet_efficiency_table`, rp, pp, 모두 [0.95, 0.9, 0.85] |

관성 키 (CLI 키 → Nuri 키워드, 기본값은 모두 Simscape의 0.001, 반지름만 따로 적음):

| 블록 | 키 |
|---|---|
| Planetary, Compound | `sun_inertia` → `sun_inertia_kg_m2`, `ring_inertia` → `ring_inertia_kg_m2`, `carrier_inertia` → `carrier_inertia_kg_m2`, `carrier_radius` → `carrier_radius_m` (0.01), `planet_inertia` → `planet_inertia_kg_m2`, `planet_mass` → `planet_mass_kg` |
| Double-Pinion | `sun_inertia`, `sun_radius` → `sun_radius_m` (0.01), `ring_inertia`, `carrier_inertia`, `inner_planet_inertia` → `inner_planet_inertia_kg_m2`, `inner_planet_mass` → `inner_planet_mass_kg`, `inner_planet_radius` → `inner_planet_radius_m` (0.01), `outer_planet_inertia`, `outer_planet_mass`, `outer_planet_radius` → `outer_planet_radius_m` (0.02) |
| Ravigneaux | `small_sun_inertia` → `small_sun_inertia_kg_m2`, `large_sun_inertia` → `large_sun_inertia_kg_m2`, `ring_inertia`, `carrier_inertia`, `inner_carrier_radius` → `inner_carrier_radius_m` (0.01), `outer_carrier_radius` → `outer_carrier_radius_m` (0.02), `inner_planet_inertia`, `inner_planet_mass`, `outer_planet_inertia`, `outer_planet_mass` |

관성 부품 순서 (`composite_parts`): Planetary, Compound는 S, R, C, P. Double-Pinion은 S, R, C, Pi, Po. Ravigneaux는 SS, SL, R, C, Pi, Po. 하위 이름은 `inertia_<마디>`다.

## 검수 에이전트가 미리 바꾼 것 (구현 에이전트는 바꾸지 않는다)

1. `packages/NuriNetwork/src/dependent_states.jl` (커밋 d259d2b, 049와 비트 단위로 같은 결과):
   - `check_structural_null`: 열 최대를 한 번만 구하고 0인 W 원소를 건너뛴다. 풀이마다 **첫 반복의 J(z)로만** 검사한다. 이유: 이 검사가 Newton 시간의 76%였다 (RV1). 검사는 예외만 던지므로 값이 바뀌지 않는다. 대신 둘째 반복부터의 J(z)는 검사하지 않는다. 지금까지 이 검사가 둘째 반복에서만 실패한 사례는 없다 (전체 시험 11590개, 벤치마크 2576개).
   - 미분한 제약의 행 W_sᵀB_xD를 모드 준비와 D 갱신 때만 곱해 저장한다 (`update_constraint_rows!`). RV1이 약 1.3배 더 빨라졌다.
2. `packages/NuriODE/src/bdf_newton.jl`: BDF·NDF 차분 Jacobian 간격의 하한을 atol에서 atol/rtol로 바꾼다 (`jacobian_floor`). 아래 "표 구간 모드"의 BDF 문제를 고친다. 전체 벤치마크 2576개 통과. 049와 BDF·NDF 줄 519개의 값이 바뀌었다. 가장 나빠진 값은 2.1배 (BRAKE D1 NDF rtol 1e-8, 3.0e-8 → 6.4e-8, 한계 안)다. 사건 수는 4줄에서 줄었다: SY3 NDF rtol 1e-10 44 → 31 (046 B3의 가짜 떠남·닿음 쌍이 사라짐), SY3 BDF·NDF rtol 1e-8 32 → 31, SY2 BDF rtol 1e-8 55 → 53. 전체 시험은 아래 "기존 테스트 변경" 1건 뒤에 통과.

## 표 구간 모드 (`:temperature`)

η(T)는 표 점에서 꺾인다. DOPRI5는 꺾임을 지나는 걸음에서 오차 추정이 틀려 걸음을 많이 버린다. 025의 규칙 (모드마다 매끄러운 법칙, 꺾임은 감시 함수)을 따른다.

- `PlanetaryMesh`가 `:temperature`이면 감시 함수 n개 (n = 표 점 수): g_k = T_H − T_k (k = 1..n), 방향 0.
- 모드 m (0..n)은 T 이하인 표 점의 수다 (`searchsortedlast(temperature_table_K, T)`).
  - m = 0: η = η_1, dη/dT = 0. m = n: η = η_n, dη/dT = 0.
  - 1 ≤ m ≤ n − 1: 구간 m의 직선을 구간 밖까지 늘린다. η = η_m + s_m (T − T_m), s_m = (η_{m+1} − η_m)/(T_{m+1} − T_m), dη/dT = s_m.
- `next_mode(mesh, mode, k)`: mode = k − 1이면 k, mode = k이면 k − 1, 아니면 mode.
- `settled_mode`: tol = 1e-9 |T|. 아래 경계 T_m − tol (m ≥ 1, 아니면 −∞)과 위 경계 T_{m+1} + tol (m < n, 아니면 +∞) 사이면 모드를 그대로 둔다. 밖이면 `searchsortedlast(temperature_table_K, T)`.
- `initial_mode`는 기본값 0을 쓴다. 처음 모드는 `settled_mode`가 정한다 (시제품과 같다).
- `:none`, `:constant`는 감시 함수가 없다.
- 효과 (시제품, 1회차 시간 판정): PG3, RV2의 모든 점이 합격했다 (모드 없이는 불합격).
- 모드가 있으면 BDF·NDF rtol 1e-6에서 PG3, RV2가 "inconsistent dependent states"로 멈추고, ST1 NDF rtol 1e-8이 4.2e-4 (사건 9개)가 됐다. 원인: 차분 간격 sqrt(eps) max(|x_j|, atol)이 0 근처 상태에서 1e-17까지 작아져, 차분이 반올림 잡음이 됐다. 잡음이 Newton 행렬의 제약 방향 (W_sᵀ J = 0)을 깨서, 상태가 속도 제약에서 걸음마다 조금씩 벗어났다 (PG3 BDF rtol 1e-6, t = 0.305 s에서 상대 2.9e-7. 회로망의 W_sᵀ ẋ는 모든 호출에서 1e-16). 하한 atol/rtol (MATLAB `odearguments`의 유의 문턱)이면 세 경우가 모두 풀린다 (위 "미리 바꾼 것" 2).

## 단위 테스트 (`packages/NuriNetwork/test/planetary_gears.jl`, `runtests.jl`에 더한다)

풀이는 따로 적지 않으면 DOPRI5 rtol 1e-10, atol 1e-13이다.

1. 합성 부품 펼침: 블록 7개마다 하위 이름과 순서가 위 표와 같다. 예: `PlanetaryGear(; inertia=true, friction_model=:temperature)`를 "pg"로 더하면 "pg/sun_planet", "pg/ring_planet", "pg/inertia_S", "pg/inertia_R", "pg/inertia_C", "pg/inertia_P", "pg/thermal_mass"이고 안쪽 마디는 "pg/P" 하나다. 바깥 포트 수: `:temperature`가 아니면 H가 없다.
2. 원자성 (046과 같은 방식): 마디 수가 틀림, 분야가 틀린 마디 (H 자리에 회전 마디), 이미 있는 이름 "pg/ring_planet". 오류가 나고 회로망의 부품 수, 마디 수, 이름이 바뀌지 않는다.
3. 검사 오류 (`ArgumentError`): kind `:worm`, friction_model `:viscous`, ratio 0, `:ring_planet` ratio 1, efficiency 0, efficiency 1.1, power_threshold_W 0, viscous −1, 표 길이 1, 두 표 길이 다름, 온도표 [300, 300, 320], 효율표 원소 0, NaN 하나. 합성 기어: ring_sun_ratio 1, ring_small_sun_ratio = ring_large_sun_ratio, 벡터 길이 틀림, thermal_mass_J_K 0, inertia=true에서 관성 0, Ravigneaux r_oc = r_ic. 오류가 아닌 것: efficiency 1.
4. 정적 토크 (`static.jl`, 기대값은 BigFloat Newton 직접 풀이). 회로망: `ControlledAngularVelocitySource` vL (마디 nL − ground) → `TorqueSensor` sL (nL − L), vC (nC − ground) → sC (nC − C), `ControlledTorqueSource` (F − ground, 입력 1 N·m), `PlanetaryMesh(; kind, ratio, friction_model=:constant, efficiency, power_threshold_W, viscous_N_m_s_rad)`의 포트 (C, X, Y)는 `:sun_planet`과 `:planet_planet`이면 (C, F, L), `:ring_planet`이면 (C, L, F). 입력은 상수 (ω_L, ω_C, 1). t = 0.1 s의 센서 출력 (sL, sC)이 기대값과 1e-12 안이다.

   | kind | g | η | p_th | μ | ω_L | ω_C | sL 기대값 | sC 기대값 |
   |---|---|---|---|---|---|---|---|---|
   | sun_planet | 2 | 0.9 | 0.5 | 0.1 | 2 | 0.3 | 0.7255555198838248 | −1.7255555198838248 |
   | sun_planet | 2 | 0.9 | 0.5 | 0.1 | −2 | 0.3 | 0.22000000549603366 | −1.2200000054960336 |
   | ring_planet | 3 | 0.8 | 0.2 | 0.05 | 1.5 | −0.4 | −0.17166666681822149 | −0.8283333331817785 |
   | ring_planet | 3 | 0.8 | 0.2 | 0.05 | −1.5 | −0.4 | −0.4716666641089889 | −0.5283333358910111 |
   | planet_planet | 1.5 | 0.85 | 0.3 | 0.02 | 0.7 | 0.1 | 0.7963126565577074 | −1.7963126565577074 |
   | sun_planet | 2 | 0.9 | 0.5 | 0 | 0.31 | 0.3 | 0.49933028319213213 | −1.4993302831921322 |

   (시제품 회로망과 직접 풀이의 차이: 최대 2.2e-16.)
5. 동력 보존: 4번 회로망에서 `friction_model=:none`, μ = 0이면 센서 토크 × 속도의 합 sL ω_L + sC ω_C + 1 · ω_F (ω_F는 F 마디 속도)가 1e-12 · max(1, 각 항 크기) 안이다. 세 kind 모두.
6. Jacobian: kind 셋 × friction_model 셋 (`:temperature`는 표 [280, 300, 320], [0.95, 0.9, 0.85], 모드 1과 2), μ 0.01. 점마다 해석 Jacobian과 중앙 차분 (간격 1e-6)의 차이 ≤ 1e-6 · max(1, |원소|). 차분 도우미는 `backlash_dog_clutch.jl`의 `backlash_difference_jacobian`과 같은 방식으로 만든다. 점: 손실 쪽 동력이 양수인 점과 음수인 점, 4 t_L w/p_th가 0.3 근처인 점 (tanh가 휘는 곳).
7. 표 구간 모드 (표 [280, 300, 320]): `settled_mode(mesh, view, point, 시작 모드)`가 아래 결과를 낸다. 경계에서 tol 안이면 시작 모드를 유지한다 (위 규칙. 사건 직후의 모드를 지키기 위해서다).

   | 시작 모드 | T [K] | 결과 | 이유 |
   |---|---|---|---|
   | 3 | 279 | 0 | 범위 밖, `searchsortedlast` |
   | 0 | 280 | 0 | 위 경계 280 + tol 안 |
   | 1 | 280 | 1 | 아래 경계 280 − tol 안 |
   | 0 | 290 | 1 | 범위 밖 |
   | 0 | 300 | 2 | 범위 밖, `searchsortedlast` = 2 |
   | 1 | 300 + 1e-8 | 1 | tol = 3e-7 안 |
   | 1 | 301 | 2 | 범위 밖 |
   | 0 | 330 | 3 | 범위 밖 |

   감시 함수 g = T − T_k. `next_mode`가 위 규칙과 같다. 모드 1, T = 310 (구간 밖으로 늘림)에서 η = 0.95 − 0.0025 · 30 = 0.875.
8. 손 조립과 같음: 모델 8개를 합성 부품과 손 조립 (`assembly=:hand`: `PlanetaryMesh`, `Inertia`, `ThermalMass`와 안쪽 마디를 같은 순서로 직접 더함)으로 DOPRI5 rtol 1e-8 (atol 1e-11)과 NDF rtol 1e-8로 풀면 시각, 출력, 사건 목록이 `==`로 같다.
9. 모델 8개 (DOPRI5 rtol 1e-10): 기준해 상대 오차 ≤ B1 한계, 사건 수 = B3 값.
10. 희소·조밀 (`linear_solver=:sparse`와 `:dense`, DOPRI5 rtol 1e-10): 8개 모델 출력 차이 ≤ 1e-10 · max(1, 최대 크기), 사건 수 같음.
11. CLI: 예제 (PG3)가 fixture PG3 (DOPRI5 rtol 1e-8, atol 1e-11)과 `==`. CLI 키가 API 부품과 같은 결과를 낸다: DP1 (`model_inertia = true`와 관성 키), ST1 (`sun_planet`, `planet_planet`, `ring_planet`, `friction_model = "thermal"`), 사례 글로. `friction_model = "viscous"`는 오류 ("unknown gear friction model viscous; available: none, constant, thermal").

## 벤치마크 (`benchmarks/bench_planetary.jl`, `run.jl`이 자동으로 찾는다)

줄 `PLANETARY <모델> <방법> rtol=<값> reference=<상대 오차> simscape=<상대 차이> events=<사건 수>`.

| 검사 | 판정 |
|---|---|
| B1 기준해 | 8개 모델 × DOPRI5, BDF, NDF × rtol 1e-6, 1e-8, 1e-10 (atol 1e-3 rtol). 상대 오차 ≤ 아래 표 |
| B2 Simscape | rtol 1e-10 결과와 Simscape CSV의 상대 차이 ≤ 아래 표 |
| B3 사건 수 | rtol 1e-10, 세 방법: PG3 6, RV2 12, ST1 6, 나머지 0 |

상대 오차는 열마다 max |차이| / max(1, 열 최대 크기)의 최대다 (`cmp.jl`의 `rel`).

B1 한계 (시제품 측정의 3배를 유효 숫자 1개로 올림. 칸마다 rtol 1e-6, 1e-8, 1e-10):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| PG1 | 2e-6, 3e-8, 3e-10 | 2e-5, 3e-7, 6e-9 | 2e-5, 3e-7, 6e-9 |
| PG2 | 2e-4, 7e-7, 2e-8 | 2e-5, 4e-7, 8e-9 | 2e-5, 4e-7, 7e-9 |
| PG3 | 2e-4, 3e-7, 2e-9 | 2e-5, 3e-7, 5e-9 | 1e-5, 2e-7, 5e-9 |
| CP1 | 2e-4, 2e-6, 3e-9 | 7e-6, 2e-7, 3e-9 | 7e-6, 2e-7, 4e-9 |
| DP1 | 2e-5, 4e-8, 9e-10 | 5e-6, 1e-7, 3e-9 | 5e-6, 9e-8, 3e-9 |
| RV1 | 5e-5, 9e-8, 7e-10 | 6e-6, 9e-8, 2e-9 | 5e-6, 2e-7, 2e-9 |
| RV2 | 5e-5, 8e-8, 9e-10 | 7e-6, 9e-8, 2e-9 | 1e-5, 2e-7, 3e-9 |
| ST1 | 2e-4, 7e-8, 6e-9 | 7e-6, 2e-7, 3e-9 | 2e-5, 2e-7, 3e-9 |

시제품 측정 (`measure.jl`, 차분 하한 atol/rtol, 자동 절대 허용치 꺼짐):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| PG1 | 4.19e-07, 7.77e-09, 8.24e-11 | 3.38e-06, 8.05e-08, 1.73e-09 | 3.83e-06, 7.73e-08, 1.73e-09 |
| PG2 | 5.97e-05, 2.33e-07, 4.98e-09 | 5.15e-06, 1.21e-07, 2.54e-09 | 5.12e-06, 1.19e-07, 2.26e-09 |
| PG3 | 5.32e-05, 7.93e-08, 5.20e-10 | 5.32e-06, 7.79e-08, 1.50e-09 | 3.05e-06, 6.00e-08, 1.44e-09 |
| CP1 | 5.20e-05, 4.11e-07, 7.76e-10 | 2.28e-06, 4.30e-08, 8.90e-10 | 2.26e-06, 3.53e-08, 1.12e-09 |
| DP1 | 4.00e-06, 1.16e-08, 3.00e-10 | 1.35e-06, 3.05e-08, 7.53e-10 | 1.66e-06, 2.97e-08, 7.19e-10 |
| RV1 | 1.47e-05, 2.93e-08, 2.21e-10 | 1.98e-06, 2.81e-08, 6.30e-10 | 1.55e-06, 3.46e-08, 6.31e-10 |
| RV2 | 1.34e-05, 2.51e-08, 2.86e-10 | 2.18e-06, 2.93e-08, 5.14e-10 | 3.03e-06, 3.56e-08, 6.96e-10 |
| ST1 | 4.01e-05, 2.26e-08, 1.74e-09 | 2.10e-06, 3.64e-08, 7.57e-10 | 5.88e-06, 3.53e-08, 7.89e-10 |

B2 한계 (rtol 1e-10 측정 세 방법의 최대 × 3, 유효 숫자 1개로 올림. 모든 방법에 같은 한계):

| 모델 | 한계 | 측정 (DOPRI5, BDF, NDF) |
|---|---|---|
| PG1 | 6e-9 | 3.46e-10, 1.78e-09, 1.78e-09 |
| PG2 | 2e-8 | 4.77e-09, 2.87e-09, 2.48e-09 |
| PG3 | 5e-9 | 5.38e-10, 1.45e-09, 1.39e-09 |
| CP1 | 4e-9 | 8.18e-10, 8.38e-10, 1.12e-09 |
| DP1 | 3e-9 | 4.08e-10, 7.71e-10, 7.67e-10 |
| RV1 | 2e-9 | 4.93e-10, 5.82e-10, 5.78e-10 |
| RV2 | 3e-9 | 3.82e-10, 4.79e-10, 6.74e-10 |
| ST1 | 6e-9 | 1.81e-09, 7.48e-10, 7.79e-10 |

희소·조밀 (시제품, BDF rtol 1e-8): 8개 모델 모두 차이 0.

## 속도 판정 (검수 에이전트, 시제품, 2026-12-09, 1회차)

같은 정확도의 시간 비 (Nuri ÷ MATLAB, 점마다의 비, 중앙/최대). Nuri는 시제품 (`nuri_wp.jl`), MATLAB은 `simscape_planetary_timing.m`이다. 차분 하한을 바꾸기 전의 측정이다.

| 모델 | dopri5/ode45 | bdf/ode15s | ndf/ode15s |
|---|---|---|---|
| PG1 | 0.055 / 0.095 | 0.035 / 0.074 | 0.035 / 0.073 |
| PG2 | 0.38 / 0.53 | 0.15 / 0.30 | 0.15 / 0.30 |
| PG3 | 0.47 / 0.62 | 0.50 / 0.75 | 0.53 / 0.79 |
| CP1 | 0.29 / 0.68 | 0.22 / 0.48 | 0.22 / 0.48 |
| DP1 | 0.60 / **1.31** | 0.39 / 0.86 | 0.41 / 0.85 |
| RV1 | 0.75 / **1.41** | 0.47 / **1.20** | 0.49 / **1.21** |
| RV2 | 0.49 / 0.88 | 0.84 / **1.04** | 0.86 / **1.03** |
| ST1 | 0.61 / **1.60** | 0.87 / **1.29** | 0.76 / **1.29** |

판정: 불합격 점이 있다 (DP1, RV1, RV2, ST1, 모두 rtol ≤ 1e-9의 좁은 허용 오차).

원인 (검수 에이전트 확인, `prototypes/050-planetary-gears/diag/`):

- 걸음당 비용이 아니라 같은 걸음의 정확도 차이다. RV1 rtol 1e-10에서 ode45의 실제 걸음 시각 989개를 Nuri에 그대로 강제하면 Nuri scd 10.03, ode45 11.44다.
- 맞물림 토크를 상태로 두는 정식화 (Simscape 방식)는 같은 격자에서 10.74다. 차이의 약 절반이다. 나머지는 아직 모른다.
- 오차는 동력이 뒤집히는 전이 구간의 기록에 모인다 (RV1 1.10~1.24 s, 2.08~2.22 s 등. ST1 DOPRI5 rtol 1e-10의 최대도 t = 2.1 s 한 기록).

사용자 결정 (2026-12-09): 050은 완성을 먼저 한다. 정확도 개선 (정식화 연구)은 후속 작업에서 한다. 이 작업의 속도 기준은 "구현이 시제품보다 느리지 않다"이다. 검수 에이전트가 번갈아 측정 10회차로 시제품의 표와 비교하고, 불합격 점은 문제 기록과 후속 작업에 넘긴다.

## 허용 의존성

새 의존성 없음.

## 합격 기준

1. 단위 테스트 1~11, 벤치마크 B1~B3 통과.
2. 기존 벤치마크 줄과 기존 CLI 예제 출력 불변 (새 예제의 구조 줄 하나는 예외. 실행 시간 값은 문자 비교에서 뺀다).
3. 루트 `Pkg.test()` 통과.
4. `planetary_work_precision.jl`이 CSV를 쓴다 (데이터 536줄 + 머리줄 1 = 537줄). 속도 판정은 검수 에이전트가 한다.

## 기존 테스트 변경

검수 에이전트가 미리 바꿨다 (사용자 승인 2026-12-09): `packages/NuriSystem/test/system_speed.jl`의 "희소와 밀집 BDF 끝 값" 비교에 절대 하한을 넣었다. 차이가 1e-16 (시험의 atol 1e-8의 1e-8배) 이하이면 같다고 본다. 이유: 차분 하한을 바꾼 뒤 synchronizer 예제의 상태 7 (내내 약 2e-45, 반올림 찌꺼기)이 2.1e-45와 4.2e-45로 갈려 상대 차이 0.5가 됐다.

구현 에이전트가 바꿀 기존 테스트는 없다.

## 범위 밖

- Sun-Planet Bevel, Sun-Planet Worm Gear (051).
- 맞물림 토크를 상태로 두는 정식화와 좁은 허용 오차의 정확도 개선 (후속 작업).
- 맞물림 부품의 열 질량 상태 (손실 열이 z에 비선형이라 종속 상태 처리의 가정이 깨진다. 위 "열 처리 구조").

## 결정 이유

| 결정 | 이유 | 근거 |
|---|---|---|
| 열 질량을 맞물림 밖 `ThermalMass`에 둔다 | 종속 상태 처리는 ẋ = D z + d (z에 선형)를 가정한다. 손실 열은 z에 비선형이다 | ST1은 H를 공유해 열 질량 상태가 종속이 된다. 이 구조로 기준해와 1.7e-9 (DOPRI5 rtol 1e-10) |
| 효율표 꺾임마다 감시 함수 (표 구간 모드) | DOPRI5가 꺾임을 지나는 걸음에서 오차를 잘못 추정한다 (025 규칙) | 시제품 시간 판정에서 PG3, RV2가 모든 점 합격 (모드 없이는 불합격) |
| 동력 부호 감시 함수를 두지 않는다 | 걸음만 자르고 정확도를 높이지 못했다 | RV1이 더 느려졌다 (시제품 `NURI_POWER_GUARD`) |
| 차분 Jacobian 하한 atol/rtol | 0 근처 상태의 간격이 반올림보다 작아지면 Newton 행렬이 제약 방향을 깨서 상태가 제약에서 벗어난다 | PG3·RV2 BDF·NDF rtol 1e-6 오류, ST1 NDF rtol 1e-8 4.2e-4 (사건 9개)가 모두 풀림 |
| 구조 검사를 풀이의 첫 반복에서만 | Newton 시간의 76%였다. 값은 바뀌지 않는다 | RV1 3.1배, 전체 시험·벤치마크 비트 단위로 같음 |
| Chord Newton (분해 재사용)을 쓰지 않는다 | 동기 장치 모델에서 다른 해로 갔다 | SI2 BDF 사건 15 → 43, SY4 NDF 오류 |
| 속도 불합격 점을 후속 작업으로 넘긴다 | 원인이 정식화 (토크를 상태로 둠)라서 회로망 구조를 크게 바꿔야 한다. 사용자 결정 | 같은 격자 scd: Nuri 10.03, 토크 상태 10.74, ode45 11.44 |
