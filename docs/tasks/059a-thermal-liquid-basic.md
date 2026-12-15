# 059a — 열액체 (TL) 영역과 기본 블록 14개

묶음 8 (유체)의 첫 작업이다. Codex 사용량 한도 (2026-12-19까지) 동안 사용자 결정 ("그냥 너가 직접해 이 동안", 2026-12-14)에 따라 검수 에이전트가 직접 구현한다.
Pipe (TL)와 기계 변환기 2개는 059b로 나눈다.

## 영역: 동반 절점

열액체 포트 하나는 절점 두 개로 나눈다.

| 절점 | 영역 | 위치량 | 흐름량 |
|---|---|---|---|
| 이름 그대로 (예: `n1`) | `ThermalLiquid` | 압력 p [Pa] | 질량 유량 ṁ [kg/s] |
| 이름 + `#T` (예: `n1#T`) | `ThermalLiquidEnergy` | 온도 T [K] | 에너지 유량 Φ [W] |

- 부품은 `port_node_suffixes`로 포트마다 `("", "#T")`를 정한다. 망은 `add_component!`의 절점 이름에 접미사를 붙여 두 절점을 만든다.
- `ground`는 그대로 `ground`다 (Absolute Reference (TL): p = 0, T = 0).
- 사용자 절점 이름은 `#T`로 끝날 수 없다.
- 부품은 `initial_internals`로 내부 미지수의 시작값을 정한다 (온도는 0 K가 아니라 293.15 K 근처).

이렇게 하면 기존 망 조립, 야코비안, 종속 상태 처리를 그대로 쓴다.

## 물성 (`ThermalLiquidFluid`)

- 표: 온도 격자 × 압력 격자의 ρ, β (체적 탄성 계수), α (열팽창 계수), u, c_p, ν, k. 열 방향이 압력이다.
- ρ, β, α, u, c_p는 쌍선형 보간과 선형 연장, ν, μ = νρ, k, Pr은 쌍선형 보간과 가장 가까운 값 연장이다.
- 공기 혼합 (공기 비율 a, 기체 상수 287 J/(kg·K)): Simscape R2026a와 같은 혼합 ρ, β, α, ν. 용해를 켜면 p_atm과 p_crit 사이에서 θ = 1 − (3s² − 2s³)로 섞는다.
- 범위: T_min, T_max, p_min, p_max (저장조 입력을 이 범위로 자른다).
- `ThermalLiquidSettingsTL`이 연결 묶음에 물성을 준다. 같은 열액체 연결 묶음에 출처가 둘이면 오류다. 설정 블록이 없으면 기본 물을 쓴다.

### 기본 물 (사용자 결정 2026-12-15: 공개 표준식으로 직접 계산)

- 열역학 물성: IAPWS-IF97 영역 1. 점도: IAPWS 2008 (임계 증강 μ₂ = 1). 열전도도: IAPWS 2011 산업용 식 (임계 증강 포함).
- 격자: T = 273.16:10:373.16 K (11개), p = 0.01, 0.1, 5, 10, …, 50 MPa (12개). Simscape 기본 격자와 같다.
- 공기 0.5 %, 용해 없음, p_crit 3 MPa. MathWorks 표 값은 저장소에 넣지 않는다.
- MathWorks 기본 표와의 차이: ρ 3.3e-4, β 3.6e-3, u 2.9e-3, c_p 7.8e-4, ν 2.5 % (보통 4e-4), k 1 % (보통 0.3 %). α는 α ≈ 0인 273 K 근처에서 9 %다.
  MathWorks가 다른 상관식을 쓴 것으로 본다. 벤치마크는 두 쪽에 같은 표를 넣으므로 이 차이는 비교에 들어가지 않는다.

## 포트 대류 (Simscape R2026a와 같음)

포트 단면적 S, 지름 L = √(4S/π), k_cv = k/c_p (293.15 K, p_atm에서 가장 가까운 값), G = k_cv S/L일 때

- M = √(ṁ² + 4G²), ṁ⁺ = (M + ṁ)/2, ṁ⁻ = (M − ṁ)/2 (ṁ은 부품으로 들어가는 방향).
- 에너지: Φ = ṁ⁺ u(T_node, p) − ṁ⁻ u_I + ṁ p/ρ(T_c, p).
- 풍상 온도 T_c (내부 미지수): u(T_c, p) = (ṁ⁺ u(T_node, p) + ṁ⁻ u_I)/M. 조립에서는 이 식에 상수 2G를 곱한다 (행 크기를 맞춤, 해와 Newton 걸음은 같다).
- 꺾임 (ṁ = 0, 표 칸 경계)은 매끈한 M과 표 보간의 꺾임뿐이다. 사건 처리를 하지 않는다.

## 블록

| Simscape 블록 | Nuri 타입 | 사례 파일 type | 내부 미지수 |
|---|---|---|---|
| Thermal Liquid Settings (TL) | `ThermalLiquidSettingsTL` | `thermal_liquid_settings_tl` | 없음 |
| Absolute Reference (TL) | 절점 `ground` | — | — |
| Reservoir (TL) | `ReservoirTL` | `reservoir_tl` | ṁ, Φ, T_c |
| Cap (TL) | `CapTL` | `cap_tl` | 없음 |
| Infinite Flow Resistance (TL) | `InfiniteFlowResistanceTL` | `infinite_flow_resistance_tl` | 없음 |
| Flow Resistance (TL) | `FlowResistanceTL` | `flow_resistance_tl` | ṁ, Φ_A, Φ_B, u_I, T_cA, T_cB |
| Local Restriction (TL) | `LocalRestrictionTL` | `local_restriction_tl` | 같음 |
| Constant Volume Chamber (TL) | `ConstantVolumeChamberTL` | `constant_volume_chamber_tl` | 포트마다 ṁ, Φ, T_c; Q |
| Pressure Source (TL) | `PressureSourceTL` | `pressure_source_tl` | 2포트 정상 부품과 같음 |
| Flow Rate Source (TL) | `FlowRateSourceTL` | `flow_rate_source_tl` | 같음 |
| Flow Rate Sensor (TL) | `FlowRateSensorTL` | `flow_rate_sensor_tl` | ṁ, Φ |
| Pressure & Temperature Sensor (TL) | `PressureTemperatureSensorTL` | `pressure_temperature_sensor_tl` | 없음 |
| Thermodynamic Properties Sensor (TL) | `ThermodynamicPropertiesSensorTL` | `thermodynamic_properties_sensor_tl` | 없음 |
| Transport Properties Sensor (TL) | `TransportPropertiesSensorTL` | `transport_properties_sensor_tl` | 없음 |

식은 각 타입의 docstring에 있다. 요점:

- 2포트 정상 부품: 에너지 균형 Φ_A + Φ_B + P = 0, 부품 안 내부 에너지 u_I는 미지수다.
- 유동 저항: p_A − p_B = K ṁ √(ṁ² + ṁ_lam²), K = Δp_nom/ṁ_nom², ṁ_lam = 1e-3 ṁ_nom.
- 국부 조임: p_A − p_B = ½ ρ̄ v √(v² + v_c²)(1 − r²) λ (압력 회복 λ, v_c = Re_c ν̄ √(π/(4S))/C_d). 가변 면적은 입력을 [S_min, S_max]로 자른다.
- 두 유량 법칙은 역함수 꼴 ṁ = g(Δp)로 푼다 (ṁ = 0 근처에서 Newton 걸음이 커지지 않는다. 문제 기록 참고).
- 체적실: (ṗ/β − Ṫα)ρV = Σṁ, ṗ(ρh/β − Tα)V + Ṫ(c_p − hα)ρV = ΣΦ + Q. 표 값 β, α, c_p를 쓰므로 표가 서로 맞지 않으면 ρ(T, p)V가 정확히 보존되지 않는다 (Simscape와 같다).
- 저장조: 입력 p, T를 표 범위로 자른다. 입력 순서는 (압력, 온도)다.
- 원천: 등엔트로피 일률 P = ṁ (p_B − p_A)/ρ̄. 부피 유량 원천은 흘러 들어가는 쪽의 풍상 밀도로 ṁ을 만든다.

## 풀이 보강 (공통 코드)

- `limit_newton_step!(component, view, p, step)` (조밀·희소 경로): 부품이 Newton 보정량 항목을 줄인다 (기본은 아무것도 하지 않음). 열액체 부품은 온도 보정을 ±25 K, 내부 에너지 보정을 ±25 K × max c_p로 자른다. 해는 바뀌지 않는다.
- 망 Newton이 수렴하지 못하면 대수 미지수를 시작값으로 되돌린 다음 오류를 낸다.
- DOPRI5는 시험 단계 (k₂~k₇)에서 `ConvergenceError`가 나면 그 걸음을 거부하고 간격을 줄인다 (물리 범위를 벗어난 단계 상태). 받아들인 상태의 실패는 그대로 오류다.

## 범위 밖 (옵션 목록에 추가)

- 물성 범위 검사의 경고·오류 모드 (`input_error_spec`), 유효성 행렬, 1차원 표 매개변수화, 다른 물성 매개변수화 (상수 물성, 사용자 함수).
- Pipe (TL), 기계 변환기 (TL)는 059b다.

## 벤치마크 (`benchmarks/bench_thermal_liquid_basic.jl`)

- T1: 작은 기름 표 (3×3), 공기 1 %, 용해 있음. 저장조 → 압력 원천 → 고정 국부 조임 → 2포트 체적실 (열 저항으로 열 질량) → 유동 저항 → 대기 저장조, 센서 전부.
- T2: 기본 물 표 (11×12), 공기 0.5 %, 용해 없음. 입력 저장조 (p, T 입력) → 가변 국부 조임 → 3포트 체적실 → 부피 유량 원천 → 유량 센서 → 대기, 체적실 C → 유동 저항 → 대기. 상태가 표 칸 경계 (p = 5 MPa, T 10 K 간격)를 지난다.
- 기준: MATLAB ode89 독립 기준해 (`thermal_liquid_basic_reference.m`, RelTol 1e-13)와 같은 블록의 Simscape 모델 (`simscape_thermal_liquid_basic.m`, ode15s RelTol 1e-10; T2는 AbsTol 1e-10).
- 한계: 측정값의 4배를 유효 숫자 1개로 올린 값.

## 단위 테스트 (`packages/NuriNetwork/test/thermal_liquid_basic.jl`)

1. 매개변수 검사, 절점 접미사와 절점 개수 오류.
2. 표 조회와 혼합물: 격자값, 칸 평균, u의 선형 연장, ν의 가장 가까운 값, 대기 혼합 밀도의 닫힌 식.
3. 모든 부품이 든 망의 해석 야코비안과 중심 차분 (두 유량 방향).
4. 정상 유량의 닫힌 식: K ṁ √(ṁ² + ṁ_lam²) = Δp, 질량 원천과 부피 센서 Vρ = ṁ.
5. 닫힌 체적실 (Q = 500 W)과 체적실 식의 RK4 적분.
6. 물성 전파와 두 번째 설정 블록의 충돌 오류.
7. T1, T2 독립 기준해 (rtol 1e-10).
8. 사례 파일과 API의 일치, 잘못된 값의 오류.
9. 기본 물: IF97 표 5, 점도 표 4, 열전도도 표 7 검증점과, MATLAB이 읽는 CSV가 식의 값과 비트까지 같음.
