# 059g2 — 2상 유체 (2P) 물성 센서 4개

묶음 8 (유체)의 작업이다. Codex 사용량 한도 동안 검수 에이전트가 직접 구현한다 (사용자 결정 2026-12-14).
059g1 계획의 나눔 (g1 분야와 기본 블록 10개, g2 물성 센서 4개, g3 원천 2개)을 따른다.

## 블록

모든 센서는 포트 A 하나 (절점 p와 짝 절점 u)이고 유량은 0이다. 절점 값 p, u를 쓴다.
ũ = ũ(u, p)는 059g1의 정규화 내부 에너지다. 표 조회는 059g1의 쌍선형 보간이다 (`v`, `T`, `s`는 선형 외삽, `ν`, `k`, `Pr`은 끝값 외삽).
켠 출력만 아래 순서로 낸다. 출력이 하나도 없으면 생성할 때 오류다. 모든 출력은 SI 단위다.

### Saturation Properties Sensor (2P) — `SaturationPropertiesSensor2P`

- `temperature_measure` (기본 켬): T_sat,l = T(0, p), T_sat,v = T(1, p).
- `pressure_measure` (기본 끔): T = T(ũ, p)일 때 p_sat,l = L(T_l(p_j), p_j; T), p_sat,v = L(T_v(p_j), p_j; T)다.
  T_l(p_j), T_v(p_j)는 온도 표의 포화 액체 행 (액체 표의 마지막 행)과 포화 증기 행 (증기 표의 첫 행)이다. L은 1차원 선형 보간과 선형 외삽이다.
- `energy_measure` (`:off` 기본, `:internal_energy`, `:enthalpy`):
  u_sat,l, u_sat,v (059g1의 포화 에너지 열, 선형 외삽). 엔탈피면 h_sat = u_sat + p v_sat다.
- `density_measure` (`:off` 기본, `:specific_volume`, `:density`): v_sat,l = v(0, p), v_sat,v = v(1, p). 밀도면 ρ = 1/v다.
- 출력 순서: (T_sat,l, T_sat,v), (p_sat,l, p_sat,v), (u 또는 h 둘), (v 또는 ρ 둘).
- 압력 범위 검사 (`pressure_check`)는 옵션 목록 ⑰에 둔다.

### Thermodynamic Properties Sensor (2P) — `ThermodynamicPropertiesSensor2P`

- 출력 순서: T [K], h [J/kg], ρ [kg/m³], v [m³/kg], s [J/(kg·K)]. 기본은 ρ만 켬.
- T = T(ũ, p), v = v(ũ, p), h = u + p v, ρ = 1/v, s = s(ũ, p).

### Transport Properties Sensor (2P) — `TransportPropertiesSensor2P`

- 출력 순서: μ [Pa·s], ν [m²/s], k [W/(m·K)], Pr [-]. 기본은 μ만 켬.
- ν, k, Pr은 끝값 외삽 표 값이다. μ = ν(ũ, p)/v(ũ, p) (v는 선형 외삽)다.

### Vapor Quality Sensor (2P) — `VaporQualitySensor2P`

- 출력 하나 X. `vapor_fraction_spec`:
  - `:quality` (기본): p < p_crit이면 X = clamp(ũ, 0, 1), 아니면 X = −1.
  - `:void_fraction`: p < p_crit이면 ũ ≤ 0에서 0, ũ ≥ 1에서 1, 그 사이에서 X = v_v ũ/(v_l + (v_v − v_l) ũ) (v_l = v(0, p), v_v = v(1, p)). 아니면 X = −1.

## 사례 파일

- `saturation_properties_sensor_2p` (`temperature_measure`, `pressure_measure`, `energy_measure`, `density_measure`),
  `thermodynamic_properties_sensor_2p` (`temperature`, `enthalpy`, `density`, `specific_volume`, `entropy`),
  `transport_properties_sensor_2p` (`dynamic_viscosity_measure`, `kinematic_viscosity_measure`, `thermal_conductivity_measure`, `prandtl_number_measure`),
  `vapor_quality_sensor_2p` (`vapor_fraction_spec`). 선택값은 문자열이다 (`"off"`, `"internal_energy"`, `"enthalpy"`, `"specific_volume"`, `"density"`, `"quality"`, `"void_fraction"`).

## 범위 밖

- 포화 압력의 범위 검사 (`pressure_check`, 옵션 목록 ⑰의 범위 검사 모드와 함께).

## 벤치마크와 시험

- P2 (정적 확인): 유량 0인 저장조 6개 (과냉 액체, 혼합 셋, 과열 증기, 대기 압력 액체)마다 포화 센서 2개 (켬 조합 둘), 열역학 센서 1개 (출력 다섯), 수송 센서 1개 (출력 넷), 건도 센서 2개 (건도, 기공률).
  같은 물성 표이므로 Simscape와 반올림 수준 (1e-12)에서 같아야 한다. 단위 시험에서 검사한다.
- TP3 (동적): 059g1 TP2 망 (과열 증기가 냉각되어 응축, 절점 n2의 ũ가 1.04에서 0.28까지)에 절점 n2의 센서를 더한다: 포화 센서 둘 (T·p·h·ρ, u·v), 열역학 센서 (출력 다섯), 수송 센서 (출력 넷), 건도 센서 둘.
  - 기준: 059g1 독립 기준해 (`two_phase_basic_reference.m`, ode89 RelTol 1e-13)의 TP2 절점 값 (p₂, u₂)에서 MATLAB로 따로 계산한 센서 값 (griddedInterpolant), 그리고 같은 블록의 Simscape 모델 (ode15s RelTol 1e-10).
  - 풀이기 3개 × rtol 3개. 한계: 측정값의 4배를 유효 숫자 1개로 올린 값.

## 단위 테스트 (`packages/NuriNetwork/test/two_phase_sensors.jl`)

1. P2 기록과 Nuri 센서 출력 (1e-12).
2. 물 성질과의 일치: 순수 상 점에서 IAPWS-IF97 값 (표 보간 오차 안), 포화 온도에서 포화 압력의 왕복.
3. 건도와 기공률의 경계: ũ ≤ 0, ũ ≥ 1, p ≥ p_crit에서 −1.
4. 매개변수 검사 (출력 없음, 잘못된 기호).
5. TP3 독립 기준해 (rtol 1e-10 한계).
6. 사례 파일과 API의 일치 (TP3 사례 파일 `examples/system/two_phase_sensors.toml`).

## 허용 의존성

없음 (표준 라이브러리만).
