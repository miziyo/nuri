# 059e2 — 습공기 (MA) 센서 3개와 Measurement Selector

묶음 8 (유체)의 여섯 번째 작업이다. Codex 사용량 한도 (2026-12-19까지) 동안 검수 에이전트가 직접 구현한다 (사용자 결정 2026-12-14).
059e1 계획의 059e2 (원천 4개, Moisture Separator, 센서 4개)를 둘로 나눈다. 이유: 원천과 분리기는 체적실의 습기 원천 포트 (새 영역)와 질량이 보존되지 않는 2포트를 더해야 해서 크다. 센서는 절점 값의 대수 함수라서 작다.

- 059e2 (이 작업): Moisture & Trace Gas Sensor, Thermodynamic Properties Sensor, Transport Properties Sensor, Measurement Selector.
- 059e3: Pressure Source, Flow Rate Source, Moisture Source, Trace Gas Source, Moisture Separator, 체적실의 습기 원천 포트 (`moisture_trace_gas_source` 상수·입력).
- 059f: Pipe (MA)와 기계 변환기 2개.

## 블록

모든 센서는 포트 A 하나이고 유량은 0이다. 절점 값 p, T, x_w (포트 대류의 안쪽 값이 아님)를 쓴다. 켠 출력만 아래 순서로 낸다.
혼합 기체 상수 R = (1 − x̂) R_a + x̂ R_w, x̂ = clamp(x_w, 0, 1)이다. 수증기 몰분율 y_w = x_w R_w/R이다.

### Moisture & Trace Gas Sensor (MA) — `MoistureTraceGasSensorMA`

- 습도 출력 W (지정 하나):
  - 상대 습도: W = (p/p_ws(T)) x_w R_w/R.
  - 비습도: W = x_w. 몰분율: W = x_w R_w/R.
  - 습도비: W = (1 − x_ag)/x_ag, x_ag는 059e1의 건공기 분율 보호식 (x_ag_min = 0.01).
  - 습구 온도: 출력 T_w [K]는 내부 미지수다. 식은 x_w = (y_ws h_vap(T_w) R_a − (1 − y_ws) R_w Δh_a) / ((R_w + y_ws (R_a − R_w)) h_vap(T_w) − (1 − y_ws) R_w (Δh_a − Δh_w))다.
    y_ws = RH_ws p_ws(T_lim)/p, T_lim = clamp(T_w, T_min, T_max), Δh_a = h_a(T) − h_a(T_w), Δh_w = h_w(T) − h_w(T_w), h_vap(T_w)다.
    p_ws만 자른 T_lim을 쓰고 엔탈피는 T_w를 그대로 쓴다 (ssc와 같음). 과포화 (x_w > x_ws)에서는 T_w > T다.
- 미량 기체 출력 G와 물방울 출력 D: 미량 기체 모델과 물방울이 없으므로 (059e1) 켜면 0이다.
- 매개변수: `humidity` (기본 켬), `humidity_spec` (5가지, 기본 상대 습도), `saturation_humidity` RH_ws (습구 온도만, 기본 1, > 0), `trace_gas`, `trace_gas_spec`, `water_droplets`. 출력이 하나 이상 켜져야 한다.

### Thermodynamic Properties Sensor (MA) — `ThermodynamicPropertiesSensorMA`

- 출력 순서: h [J/kg], ρ [kg/m³], c_p [J/(kg·K)], s [J/(kg·K)]. 기본은 ρ만 켬.
- h = (1 − x̂)(h_a(T) + Δ_a) + x̂ (h_w(T) + Δ_w). 기준 상태 (`enthalpy_reference`):
  - `:property_tables`: Δ_a = h_a,ref, Δ_w = h_w,ref (원래 표의 값. Nuri 표는 기준 온도 값을 뺀 표다).
  - `:reference_temperature_vapor`: Δ_a = Δ_w = 0.
  - `:reference_temperature_liquid`: Δ_a = 0, Δ_w = h_vap,ref.
- ρ = p/(R T). c_p = (1 − x̂) c_p,a(T) + x̂ c_p,w(T) (끝값 외삽).
- s = ∫dh/T(T) − ∫dh/T(T_atm) − R ln(p/p_atm) + s_mix. ∫dh/T = (1 − x̂) ∫dh_a/T + x̂ ∫dh_w/T (선형 외삽).
  s_mix = −((1 − x_w) R_a ln y_a + x_w R_w ln y_w), y_a = 1 − y_w. 몰분율이 0 이하이면 그 로그는 0이다.
- 측정 기준 (`measurement_basis`): `:mixture`는 위 값, `:dry_air`는 h/x_ag, ρ x_ag, c_p/x_ag, s/x_ag.

### Transport Properties Sensor (MA) — `TransportPropertiesSensorMA`

- 출력 순서: μ [Pa·s], ν [m²/s], k [W/(m·K)], Pr [-]. 기본은 μ만 켬.
- μ = (1 − y_w) μ_a(T) + y_w μ_w(T), k, Pr도 같다 (몰분율 혼합, 끝값 외삽). ν = μ R T/p.

### Measurement Selector (MA) — `MeasurementSelectorMA`

- 신호 블록이다 (회로망 부품이 아님). 입력은 체적실 출력 F의 9개 성분 [p, T, RH, x_w, y_w, HR, x_g, y_g, r_d]이다.
- 출력 다섯 개: P = F₁, T = F₂, W = F₃..F₆ 중 하나 (`moisture_spec`: 상대 습도, 비습도, 몰분율, 습도비. 습구 온도는 없다), G = F₇ 또는 F₈ (`trace_gas_spec`), D = F₉.
- 구현은 NuriSystem `Selector(width=9, indices=[1, 2, W, G, 9])`를 돌려주는 생성 함수다.

## 사례 파일

- `moisture_trace_gas_sensor_ma`, `thermodynamic_properties_sensor_ma`, `transport_properties_sensor_ma` (회로망 부품), `measurement_selector_ma` (신호 블록).

## 범위 밖

- 미량 기체 출력과 물방울 출력의 실제 값 (옵션 목록 ⑯, 미량 기체·물방울과 함께).

## 벤치마크와 시험

- P2 (정적 확인): 유량 0인 저장조 5개 (p, T, 습도) = (1.2e5 Pa, 305 K, RH 0.6), (0.9e5, 263.15, RH 0.8, 얼음 가지), (1e5, 300, x_w = 0, 로그 보호), (2e5, 400, RH 0.3), (101325, 350, y_w 0.2). 저장조마다 열역학 센서 4개 (기준 셋 × 혼합, 표 기준 × 건공기, 출력 넷), 수송 센서 1개 (출력 넷), 습도 센서 5개 (지정 다섯). 같은 물성 표이므로 Simscape와 반올림 수준 (1e-12)에서 같아야 한다. 단위 시험에서 검사한다.
- MA3 (동적): 059e1 MA2 망에 체적실 출구 절점 n2의 센서 (습구 온도, 상대 습도, h·ρ·c_p·s, μ·ν·k·Pr)와 체적실 F의 Measurement Selector 둘 (상대 습도·질량 분율, 습도비·몰분율)을 더한다. 응결 구간에서 절점이 과포화 (RH 최대 약 1.07)라서 습구 온도 > 건구 온도를 지난다.
  - 기준: 059e1 독립 기준해 (`moist_air_basic_reference.m`, ode89 RelTol 1e-13)의 MA2 절점 값 (p_c, T₂, x₂)에서 MATLAB로 따로 계산한 센서 값, 그리고 같은 블록의 Simscape 모델 (ode15s RelTol 1e-10).
  - 풀이기 3개 × rtol 3개. 한계: 측정값의 4배를 유효 숫자 1개로 올린 값.
  - 출력 시각 점검: 센서 출력에는 새 전환점이 없다 (모두 절점 값의 매끄러운 함수, 습구 온도의 T_lim 자름은 범위 밖). 059e1에서 고른 MA2 입력을 그대로 쓴다.

## 단위 테스트 (`packages/NuriNetwork/test/moist_air_sensors.jl`)

1. P2 기록과 Nuri 센서 출력 (1e-12).
2. 습구 온도: 포화 (RH = 1)에서 T_w = T, 과포화에서 T_w > T, 059e1 습구 온도 지정 (`moist_air_specific_humidity`)과 왕복.
3. 매개변수 검사 (출력 없음, RH_ws ≤ 0, 잘못된 기호).
4. 습구 온도 센서의 야코비안 (중심 차분).
5. Measurement Selector의 선택 8가지.
6. MA3 독립 기준해 (rtol 1e-10 한계).
7. 사례 파일과 API의 일치 (MA3 사례 파일 `examples/system/moist_air_sensors.toml`).

## 허용 의존성

없음 (표준 라이브러리만).
