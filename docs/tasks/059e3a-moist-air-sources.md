# 059e3a — 습공기 (MA) 압력 원천, 유량 원천, 수분 분리기

묶음 8 (유체)의 일곱 번째 작업이다. Codex 사용량 한도 (2026-12-19까지) 동안 검수 에이전트가 직접 구현한다 (사용자 결정 2026-12-14).
059e2 계획의 059e3을 둘로 나눈다. 이유: 체적실의 습기 원천 포트 S는 새 영역 (across T·x_w, through Φ·ṁ_w)과 영역 매개변수 연결이 필요해서 크다.

- 059e3a (이 작업): Pressure Source (MA), Flow Rate Source (MA), Moisture Separator (MA).
- 059e3b: 체적실 S 포트와 `moisture_trace_gas_source` (없음, 상수, 입력), Moisture Source (MA), Trace Gas Source (MA).
- 059f: Pipe (MA)와 기계 변환기 2개.

## 블록

세 블록 모두 2포트 (A, B)다. 포트마다 059e1의 매끄러운 위바람 대류 (`moist_air_port_convection`)를 쓰고, 두 포트가 안쪽 값 ht_I, x_w,I를 함께 쓴다.
부호: ṁ, Φ, ṁ_w는 포트에서 부품으로 들어가는 쪽이 양이다.

### Pressure Source (MA) — `PressureSourceMA`

- 원천 식: p_B − p_A = Δp. `:constant`는 `pressure_differential_Pa`, `:controlled`는 입력 u [Pa].
- 균형: ṁ_A + ṁ_B = 0, ṁ_w,A + ṁ_w,B = 0, Φ_A + Φ_B + P = 0.
- 일률 P (`power_spec`):
  - `:none`: P = 0.
  - `:isentropic`: ṁ ≥ 0이면 P = ṁ (ht_I − ht_in,A), 아니면 P = −ṁ (ht_I − ht_in,B).
    나가는 온도 T_out,A, T_out,B는 h(T_out) + (R T_out/p)(ṁ/S)²/2 = ht_I의 근이다 (포트 압력, x_w,I).
    등엔트로피 식: ∫dh/T(T_out,B) − R ln p_B = ∫dh/T(T_in,A) − R ln p_A, 반대 방향도 같은 꼴이다.
    ∫dh/T는 건공기와 수증기 표의 적분을 x_w,I로 섞는다 (끝값 선형 외삽). ht_in = h(T_in) + (R T_in/p)|ṁ/S|²/2.
- 내부 미지수: ṁ, Φ_A, Φ_B, ṁ_w, ht_I, x_w,I (6개), 등엔트로피이면 T_out,A, T_out,B, T_in,A, T_in,B (10개).
- 매개변수: `source_type` (기본 `:controlled`), `pressure_differential_Pa`, `power_spec` (기본 `:isentropic`), `area_A_m2`, `area_B_m2` (> 0).

### Flow Rate Source (MA) — `FlowRateSourceMA`

- 원천 식: `:mass`는 ṁ = 지정값. `:volumetric`은 ṁ = V ρ.
  - 표준 조건 (`:standard`): ρ = p_std/(R(x_std) T_std), x_std는 (p_std, T_std, RH_std)의 비습도다 (with_domain_parameters에서 표로 다시 계산).
  - 실제 조건 (`:actual`): V ≥ 0이면 ρ = p_B/(R(x_w,I) T_out,B), V < 0이면 ρ = p_A/(R(x_w,I) T_out,A).
- 균형과 일률은 압력 원천과 같다. 실제 조건 부피 유량은 `:none`에서도 T_out,A, T_out,B를 내부 미지수로 둔다 (8개).
- 매개변수: `source_type`, `flow_type` (기본 `:mass`), `mass_flow_kg_s`, `volumetric_flow_m3_s`, `volumetric_flow_conditions` (기본 `:standard`),
  `standard_pressure_Pa` (101325), `standard_temperature_K` (293.15), `standard_relative_humidity` (0.65, 0~1), `power_spec`, 면적 둘.

### Moisture Separator (MA) — `MoistureSeparatorMA`

- 질량이 보존되지 않는다: ṁ_A + ṁ_B = ṁ_w,rem, ṁ_w,A + ṁ_w,B = ṁ_w,rem, Φ_A + Φ_B = Φ_rem.
- 제거: ṁ_avg = (ṁ_A − ṁ_B)/2, ṁ_lam = (층류 비) ṁ_nom.
  ṁ_avg > 0이면 ṁ_w,rem = f ṁ_A tanh(3 ṁ_avg/ṁ_lam) x_A, ṁ_avg < 0이면 −f ṁ_B tanh(3 ṁ_avg/ṁ_lam) x_B (절점 값).
  Φ_rem = ṁ_w,rem h, h는 들어오는 쪽 절점 T에서 응결이면 h_d = h_w − h_vap, 아니면 h_w다.
- 압력 차는 ṁ_A만 쓴다: ρ_nom = 0이면 p_A − p_B = K₂ ṁ_A √(ṁ_A² + ṁ_lam²), K₂ = Δp_nom/ṁ_nom².
  ρ_nom > 0이면 p_A − p_B = K₁ ṁ_A √((ṁ_A v_in)² + (ṁ_lam v̄)²), K₁ = Δp_nom ρ_nom/ṁ_nom², v = R T/p (절점 값), v_in은 들어오는 쪽, v̄는 평균.
  뉴턴 안정을 위해 이 식을 ṁ_A에 대해 푼 역함수 꼴 (`inverse_quadratic_value`)로 쓴다.
- 출력 둘: W = ṁ_w,rem [kg/s], D = 0 (물방울 없음, 059e1).
- 내부 미지수 8개: ṁ_A, ṁ_B, Φ_A, Φ_B, ṁ_w,A, ṁ_w,B, ht_I, x_w,I.
- 매개변수: `fraction_vapor_removed` (0~1), `vapor_condensed` (기본 false), `fraction_droplets_removed` (0~1, 검사만),
  `nominal_pressure_drop_Pa`, `nominal_mass_flow_kg_s`, `nominal_density_kg_m3` (≥ 0), `area_m2`, `laminar_fraction` (> 0).

## 사례 파일

- `pressure_source_ma` (`source_type`, `pressure_differential`, `power_spec`, `area_A`, `area_B`).
- `flow_rate_source_ma` (`flow_type`, `mass_flow`, `volumetric_flow`, `volumetric_flow_conditions`, `p_std`, `T_std`, `RH_std`, ...).
- `moisture_separator_ma` (`fraction_vapor_removed`, `vapor_condensed`, `fraction_droplets_removed`, `delta_p_nominal`, `mdot_nominal`, `rho_nominal`, `area`, `laminar_fraction`).

## 범위 밖

- 체적실 S 포트, Moisture Source, Trace Gas Source (059e3b).
- 분리기의 물방울 제거 (옵션 목록 ⑯, 물방울 모델과 함께).

## 벤치마크와 시험

- P3 (정적 확인): 갈래 10개. 갈래마다 저장조 a → 유량 센서 → 장치 → 유량 센서 → 유동 저항 (1e4 Pa, 0.05 kg/s) → 저장조 b, 장치 출구에 압력·온도 센서.
  장치: 압력 원천 Δp +2e4, −3e4, 1e4 (일률 없음), 유량 원천 ṁ +0.02, −0.02, 표준 부피 0.01 (일률 없음), 실제 부피 0.005 (일률 없음), 실제 부피 −0.01 (등엔트로피),
  분리기 (응결 아님, K₂), 분리기 (응결, K₁, ρ_nom 1.2, 저장조 반대). 같은 물성 표이므로 Simscape와 1e-12 안에서 같아야 한다.
- MA4 (동적): 저장조 (1e5 Pa, 300 K, RH 0.6) → 압력 원천 (입력 1, 등엔트로피) → 유동 저항 (1e4 Pa, 0.01 kg/s, 층류 비 0.1) → 체적실 1 (0.1 m³)
  → 분리기 (f 0.5, 응결, 1e4 Pa, 0.01 kg/s, 층류 비 0.1) → 체적실 2 → 유량 원천 (실제 조건 부피 유량, 입력 2, 등엔트로피) → 유량 센서 → 저장조 (1e5 Pa, 310 K, RH 0.3).
  입력: Δp = 2e3 sin(πt) + 5e3 Pa, V = 2e-3 sin(πt + 0.3) m³/s. V가 뒤집혀 모든 흐름이 양방향이다. 출력 28개.
  - 기준: 독립 기준해 (`moist_air_basic_reference.m` MA4, ode89 RelTol 1e-13)와 같은 블록의 Simscape 모델 (ode15s RelTol 1e-10).
  - 풀이기 3개 × rtol 3개. 한계: 측정값의 4배를 유효 숫자 1개로 올린 값.
  - 출력 시각 점검: 출력 시각의 유량 원천 |ṁ| ≥ 3.2e-5 kg/s (뒤집힘 시각이 출력 시각에서 떨어진다).

## 단위 테스트 (`packages/NuriNetwork/test/moist_air_sources.jl`)

1. P3 기록과 Nuri 출력 (1e-12).
2. 균형: 원천은 질량과 수증기를 보존하고 분리기는 W만큼 뺀다. 일률 없음은 에너지 보존, 등엔트로피 압축은 에너지 증가.
3. 매개변수 검사와 내부 미지수 개수.
4. 야코비안 (중심 차분): 원천 4가지 × 두 흐름 방향, 분리기 K₁·K₂ × 두 방향.
5. MA4 독립 기준해 (rtol 1e-10 한계).
6. 사례 파일과 API의 일치 (MA4 사례 파일 `examples/system/moist_air_sources.toml`)와 잘못된 매개변수.

## 허용 의존성

없음 (표준 라이브러리만).
