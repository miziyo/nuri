# 059e3b — 습공기 (MA) 체적실 S 포트, Moisture Source, Trace Gas Source

묶음 8 (유체)의 여덟 번째 작업이다. Codex 사용량 한도 (2026-12-19까지) 동안 검수 에이전트가 직접 구현한다 (사용자 결정 2026-12-14).
059e3을 나눈 둘째 부분이다 (`docs/problems/059e3a-moist-air-sources.md` 문제 2).

## 영역

- S 포트 (습기·미량 기체 원천 포트)는 절점 둘이다. 사용자 절점 `s`는 `MoistAirSourceEnergy` (위치량 T [K], 흐름량 Φ [W]),
  짝 절점 `s#W`는 `MoistAirSourceWater` (위치량 x_w, 흐름량 ṁ_w [kg/s])다. 압력 절점은 없다.
- 습공기 포트의 #T, #W 절점과 다른 분야이므로 서로 이을 수 없다.
- 영역 매개변수: S 포트에는 Moist Air Properties를 이을 수 없다. 물성 (h_w, h_vap 표, T_min, T_max, T_atm)은 S 포트를 가진 체적실의 습공기 묶음에서 온다.
  `resolve_domain_parameters`는 한 부품 안의 포트를 `parameter_domain(domain)` (분야 무리)로 묶는다. `parameter_domain(MoistAirSourceEnergy) = MoistAir`.
  체적실과 이어지지 않은 S 묶음은 기본 물성을 쓴다.

## 블록

### Constant Volume Chamber (MA)의 `moisture_trace_gas_source`

- `:none` (기본): 059e1과 같다.
- `:constant`: 체적실 안의 상수 Moisture Source와 상수 Trace Gas Source (Simscape는 안에서 두 블록을 S에 잇는다).
  매개변수: `moisture_source_spec` (`:water_vapor`, `:water_droplets`), `vapor_from_liquid`, `moisture_mass_flow_kg_s`,
  `moisture_temperature_spec` (`:atmospheric`, `:specified`), `moisture_temperature_K`, `trace_gas_mass_flow_kg_s`, `trace_gas_temperature_spec`, `trace_gas_temperature_K`.
- `:controlled`: 열 포트 H 뒤에 S 포트를 더한다 (포트 순서 A, …, H, S). 내부 미지수 Φ_S, ṁ_w,S를 더한다 (S에서 체적실로 들어오는 흐름).
  식: T_S = T, x_w,S = x_w (체적실 상태).
- 균형식: ṁ_tot = Σṁ + ṁ_w,S − ṁ_cond, ṁ_w,tot = Σṁ_w + ṁ_w,S − ṁ_cond, Φ_tot = ΣΦ + Q_H + Φ_S − ṁ_cond h_d.
- 미량 기체 모델이 없으므로 (059e1) 미량 기체 원천의 ṁ_g,S는 식에 없다.

### 원천 유량 식 (`moisture_source_inflow`)

체적실이 받는 (ṁ_w, Φ). M > 0이면 더함, M < 0이면 뺌이다.
- T_S = T_moisture (M ≥ 0), 체적실 온도 (M < 0).
- h = h_w(T_S) (수증기), `vapor_from_liquid`이면 h_w(T_S) − h_vap(T_S).
- ṁ_w = M, Φ = M h. `:water_droplets`는 물방울 모델이 없으므로 0이다.

### Moisture Source (MA) — `MoistureSourceMA`

- 포트 S 하나. 부품으로 들어가는 흐름은 (−Φ, −ṁ_w)이고 T_S의 체적실 온도는 S 절점 온도다.
- `:controlled` (기본): 입력 (1) M [kg/s], (2) T [K], T_moisture = clamp(T, T_min, T_max).
- `:constant`: M = `moisture_mass_flow_kg_s`, T_moisture = T_atm (`temperature_spec = :atmospheric`) 또는 `moisture_temperature_K`.
- 매개변수: `source_type`, `moisture_source_spec`, `vapor_from_liquid`, `moisture_mass_flow_kg_s`, `temperature_spec`, `moisture_temperature_K` (> 0).

### Trace Gas Source (MA) — `TraceGasSourceMA`

- 미량 기체 모델이 없으므로 흐름은 0이다 (Simscape의 `trace_gas_model = none`과 같다). `:controlled`는 입력 M, T 둘을 받고 쓰지 않는다.

## 사례 파일

- `constant_volume_chamber_ma`: `moisture_trace_gas_source`, `moisture_source_spec`, `vapor_from_liquid`, `moisture_mass_flow`, `moisture_temperature_spec`, `moisture_temperature`,
  `trace_gas_mass_flow`, `trace_gas_temperature_spec`, `trace_gas_temperature`. `:controlled`이면 `nodes`의 마지막이 S 절점이다.
- `moisture_source_ma` (`source_type`, `moisture_source_spec`, `vapor_from_liquid`, `moisture_mass_flow`, `temperature_spec`, `moisture_temperature`).
- `trace_gas_source_ma` (`source_type`, `trace_gas_mass_flow`, `temperature_spec`, `trace_gas_temperature`).

## 범위 밖

- 미량 기체와 물방울 (옵션 목록 ⑯). 물방울 원천과 미량 기체 원천은 흐름 0이다.
- Simscape의 실행 중 검사 (x_w = 0에서 수증기를 빼면 오류, 더하는 습기 온도의 범위).

## 벤치마크와 시험

- MA5 (동적): 물성 T_atm = 305 K (기본값이 아님). 저장조 (1e5 Pa, 300 K, RH 0.4) → 유동 저항 (1e4 Pa, 0.01 kg/s, 층류 비 0.1)
  → 체적실 1 (0.1 m³, 상수 원천: 수증기 1e-4 kg/s, 대기 온도) → 유동 저항 → 체적실 2 (0.1 m³, S 포트).
  S에 Moisture Source (입력 M = 2e-4 sin(πt + 0.3), T = 10 sin(πt/2) + 320, 액체에서 증발)와 Trace Gas Source (같은 입력). 출력 20개 (체적실 둘의 W, F).
  - 기준: 독립 기준해 (`moist_air_basic_reference.m` MA5, ode89 RelTol 1e-13), Simscape 모델 (ode15s RelTol 1e-10).
  - 풀이기 3개 × rtol 3개. 한계: 측정값의 4배를 유효 숫자 1개로 올린 값.
  - 출력 시각 점검: M이 0을 지나는 시각 (k − 0.3/π s, 0.9045 s 등)은 출력 시각 (0.02 s 간격)에서 0.0045 s 떨어진다. 이 꺾임은 엔탈피 온도만 바꾸고 Φ = M h는 연속이다.

## 단위 테스트 (`packages/NuriNetwork/test/moist_air_moisture_sources.jl`)

1. 원천 유량 식 (더함, 뺌, 액체에서 증발, 물방울).
2. 닫힌 체적실의 보존: 질량과 수증기가 M t만큼 는다 (1e-9). 에너지는 c_p 표와 h 표의 차이 때문에 1e-4.
3. 상수 모드와 S 포트 + 상수 Moisture Source의 일치 (1e-12), T_atm 매개변수 연결.
4. 매개변수 검사, 포트·입력·내부 미지수 개수.
5. 야코비안 (Moisture Source 두 방향, S 포트 체적실).
6. MA5 독립 기준해 (rtol 1e-10 한계).
7. 사례 파일과 API의 일치 (`examples/system/moist_air_moisture_sources.toml`)와 잘못된 매개변수.

## 허용 의존성

없음 (표준 라이브러리만).
