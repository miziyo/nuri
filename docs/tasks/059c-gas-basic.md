# 059c — 기체 (G) 영역과 기본 블록 15개

묶음 8 (유체)의 세 번째 작업이다. Codex 사용량 한도 (2026-12-19까지) 동안 검수 에이전트가 직접 구현한다 (사용자 결정 2026-12-14).
Pipe (G)와 기계 변환기 2개는 059d로 나눈다.

## 영역: 동반 절점 (059a와 같음)

| 절점 | 영역 | 위치량 | 흐름량 |
|---|---|---|---|
| 이름 그대로 (예: `n1`) | `Gas` | 압력 p [Pa] | 질량 유량 ṁ [kg/s] |
| 이름 + `#T` (예: `n1#T`) | `GasEnergy` | 온도 T [K] | 에너지 유량 Φ [W] |

- `ground`는 Absolute Reference (G)다 (p = 0, T = 0). 공칭값은 p 101325 Pa, T 293.15 K다.
- 연결 묶음마다 기체 물성 (`GasProperties`)을 공유한다. 같은 기체 연결 묶음에 Gas Properties (G) 블록이 둘이면 오류다. 블록이 없으면 Simscape 기본 공기를 쓴다.

## 물성: 완전 기체 (Simscape 기본 사양)

매개변수: R (비기체 상수), Z (압축 인자), T_ref, h_ref, c_p, μ, k, T_min, T_max, p_min, p_max, T_atm, p_atm, Mach_rev.

- ρ = p/(Z R T). Simscape와 같이 로그 보호 ln*(x) = ln x (x ≥ 1), x − 1 (x < 1)로 ρ = exp(ln* p − ln(Z R) − ln* T)를 쓴다 (p [Pa], T [K]).
- h = h_ref + c_p (T − T_ref), c_v = c_p − Z R, a = √(c_p/c_v · Z R · max(T, T_min)).
- s = c_p ln* T − Z R ln* p (센서는 기준점 (p_std, T_std, s_std)로 맞춘 값을 낸다).
- μ, k는 상수, Pr = c_p μ/k.
- 기본값 (블록이 없을 때): R 287 J/(kg·K), Z 1, T_ref 293.15 K, h_ref 420 kJ/kg, c_p 1000 J/(kg·K), c_v 713 J/(kg·K), μ 18 µPa·s, k 26 mW/(m·K), T_min 1 K, p_min 1 Pa, T_atm 293.15 K, p_atm 101325 Pa, Mach_rev 0.001.
  Gas Properties (G) 블록은 c_v = c_p − Z R를 쓴다 (기본값에서 같다).

반완전 기체 (온도 1차원 표)와 실제 기체 (온도·압력 2차원 표)는 옵션 목록 ⑮로 보낸다.
이유: 범위다 (사용자 결정 2026-12-13 "기본 형태 먼저"). Simscape 기본 사양은 완전 기체다. 반완전 기체는 표 조회, 엔트로피 적분 표, 표 범위 검사를 더해야 하고 실제 기체는 2차원 로그 표와 체적실의 표 미분이 더 든다.
물성 함수는 추상 타입 `GasModel`로 디스패치한다 (완전 기체 `PerfectGas`). 반완전 기체와 습공기 (059e, 온도 1차원 표)는 같은 함수에 새 타입을 더한다.

## 포트 대류 (Simscape R2026a와 같음)

포트 단면적 S, 포트의 ṁ은 부품으로 들어가는 방향이 양이다. 부품 안의 전엔탈피 ht_I는 부품이 정한다.

- 역류 문턱 ṁ_rev = Mach_rev ρ_in a_in S. ρ_in, a_in은 절점 (p, T)의 값이다. M = √(ṁ² + ṁ_rev²), ṁ⁺ = (M + ṁ)/2, ṁ⁻ = (M − ṁ)/2.
- 들어오는 전엔탈피 ht_in = h(T_node) + (ṁ/(S ρ_in))²/2.
- 에너지: Φ = ṁ⁺ ht_in − ṁ⁻ ht_I. (Simscape는 양변을 M으로 나눈 꼴을 쓴다. Nuri는 곱한 꼴로 조립한다. 해는 같다.)
- 나가는 온도 T_out (내부 미지수): h(T_out) + (ṁ/(S ρ(T_out, p)))²/2 = ht_I. 조립에서는 이 식을 c_p로 나눈다 (행 단위 K).
- 꺾임은 없다 (M이 매끈하다). ṁ = 0에서는 Φ = ṁ_rev (ht_in − ht_I)/2로 열전도처럼 남는다.

## 블록

| Simscape 블록 | Nuri 타입 | 사례 파일 type | 내부 미지수 |
|---|---|---|---|
| Gas Properties (G) | `GasPropertiesG` | `gas_properties_g` | 없음 |
| Absolute Reference (G) | 절점 `ground` | — | — |
| Reservoir (G) | `ReservoirG` | `reservoir_g` | ṁ, Φ, T_out |
| Cap (G) | `CapG` | `cap_g` | 없음 |
| Infinite Flow Resistance (G) | `InfiniteFlowResistanceG` | `infinite_flow_resistance_g` | 없음 |
| Flow Resistance (G) | `FlowResistanceG` | `flow_resistance_g` | ṁ, Φ, ht_I, T_outA, T_outB |
| Local Restriction (G) | `LocalRestrictionG` | `local_restriction_g` | ṁ, Φ, ht_I, T_outA, T_outB, p_R, T_R, T_A, T_B, v_R |
| Constant Volume Chamber (G) | `ConstantVolumeChamberG` | `constant_volume_chamber_g` | 포트마다 ṁ, Φ, T_out; Q. 상태 p_I, T_I |
| Pressure Source (G) | `PressureSourceG` | `pressure_source_g` | ṁ, Φ_A, Φ_B, ht_I, T_outA, T_outB (등엔트로피: T_inA, T_inB) |
| Flow Rate Source (G) | `FlowRateSourceG` | `flow_rate_source_g` | 같음 |
| Flow Rate Sensor (G) | `FlowRateSensorG` | `flow_rate_sensor_g` | ṁ, Φ |
| Mach Number Sensor (G) | `MachNumberSensorG` | `mach_number_sensor_g` | ṁ, Φ |
| Pressure & Temperature Sensor (G) | `PressureTemperatureSensorG` | `pressure_temperature_sensor_g` | 없음 |
| Thermodynamic Properties Sensor (G) | `ThermodynamicPropertiesSensorG` | `thermodynamic_properties_sensor_g` | 없음 |
| Transport Properties Sensor (G) | `TransportPropertiesSensorG` | `transport_properties_sensor_g` | 없음 |

식은 각 타입의 docstring에 있다. 요점:

- 2포트 부품은 Φ_A + Φ_B + P = 0이고 두 포트 대류가 ht_I 하나를 함께 쓴다.
- 유동 저항: p_A − p_B = K ṁ √(ṁ² + ṁ_lam²) (ρ_nom > 0이면 K에 ρ_nom/ρ̄를 곱함, ρ̄ = (ρ(T_outA, p_A) + ρ(T_outB, p_B))/2), K = Δp_nom/ṁ_nom², ṁ_lam = f_lam ṁ_nom. 역함수 꼴 ṁ = g(Δp)로 푼다 (059a 문제 9).
- 국부 조임 (막힘 흐름): ssc 식과 같은 해를 갖는다. 면적비 r = S_R/S, K_tur, 층류 압력 Δp_lam = p̄ (1 − B_lam), 막힘 압력차 Δp_ch = ½ ρ_R K_a a_R, 막히지 않은 압력차 Δp = p_A − p_B를
  blend(Δp, Δp_ch, (1 − 0.02) Δp_ch, Δp_ch, Δp)로 잇는다 (3u² − 2u³). 그 결과 = ½ ρ_R K_v v_R, p_in − p_R = 조임 안의 동압 회복, ṁ = C_d ρ_R v_R S_R,
  ht_A = ht_B = h(T_R) + v_R²/2 = ht_I (ht_A, ht_B는 ṁ/(C_d ρ_A S)의 운동 에너지를 쓴다). 해에서 sign(v_R) = sign(p_A − p_B)다 (ρ_R, K, Δp_ch > 0이므로). 그래서 갈래 (K_tur_AB/BA, 막힘 blend의 부호)는 미지수 v_R이 아니라 절점 압력 차의 부호로 고른다 (Newton 반복 중에 갈래가 뒤집히지 않는다).
  속도 식은 역함수 꼴 v_R = g(Δp_b; ½ ρ_R K_tur, c/K_tur)로 푼다 (c² = (1 − r)² 2Δp_lam/ρ_R, Δp_b는 blend 결과). v_R = 0에서 앞쪽 꼴의 기울기는 8 Pa·s/m 정도라서 첫 Newton 걸음이 초음속으로 튄다.
  Newton 반복 중 p̄ ≤ 0이면 Δp_lam에 p̄ 대신 p_min을 쓴다 (물리 범위 밖에서만 다르다).
  가변 면적은 입력을 [S_min, S_max]로 자른다.
- 체적실: ṗ V ρ/p − Ṫ V ρ/T = Σṁ, ṗ V (h/(Z R T) − 1) + Ṫ V ρ (c_p − h/T) = ΣΦ + Q. 포트마다 ht_I = h_I + (ṁ/(S ρ_I))²/2. 완전 기체는 식이 서로 맞으므로 닫힌 체적실은 m과 U를 정확히 보존한다.
- 저장조: p_I = clamp(p_set, p_min, p_max), T_I = clamp(T_set, T_min, T_max), ht_I = h_I + (ṁ/(S ρ_I))²/2. 입력 순서는 (압력, 온도)다.
- 원천: 등엔트로피 일률은 c_p ln T_inA − Z R ln p_A = c_p ln T_outB − Z R ln p_B (반대쪽도), P = ṁ_A (ht_I − ht_inA) (ṁ_A > 0), ṁ_B (ht_I − ht_inB) (ṁ_A < 0), 0 (ṁ_A = 0).
  일률은 ṁ_A = 0에서 기울기가 끊긴다 (Simscape도 사건 없이 `gt`/`lt`로 가른다). Nuri도 사건 없이 가른다. 야코비안 검사는 ṁ ≠ 0에서 한다. G2는 등엔트로피 압력 원천의 흐름을 뒤집는다.
  부피 유량 원천은 실제 조건 (나가는 쪽 T_out 밀도) 또는 표준 조건 (p_std, T_std)으로 ṁ을 만든다.
- Mach 센서: Mach = min(|ṁ|/(ρ a S), 1).
- 엔탈피 꼴 식 (T_out, 국부 조임의 ht 식 셋, 등엔트로피 식 둘)은 c_p로 나누어 행 단위를 K로 맞춘다 (열 기준 피벗 검사는 행 크기를 다루지 않는다).
- 야코비안: 기체 부품의 식은 작은 전진 자동 미분 수 (`LocalDual`, 값과 국소 미지수에 대한 편미분)로 계산한다. 식을 ssc와 같은 꼴로 읽기 쉽게 쓰고 편미분을 손으로 옮기다 틀리는 일을 막는다. 절점 보존식의 ṁ, Φ 항 (선형)은 직접 더한다.

## 범위 밖 (옵션 목록에 추가)

- ⑮ 반완전 기체와 실제 기체 물성, 유효성 행렬과 범위 검사 모드 (`properties_range_check`), 입력 범위 검사 모드 (`input_error_spec`).
- Pipe (G), 기계 변환기 (G)는 059d다.

## 벤치마크 (`benchmarks/bench_gas_basic.jl`)

- G1: 기본 공기. 입력 저장조 (p, T 입력) → 가변 국부 조임 (막힘과 역류를 양쪽으로 지남) → 2포트 체적실 (열 저항으로 열 질량) → 유동 저항 → 대기 저장조. 유량 센서, Mach 센서 (작은 면적, 1에서 포화), 압력·온도 센서, 물성 센서 둘.
- G2: Gas Properties 블록 (다른 R, c_p, Z, μ, k). 저장조 → 등엔트로피 압력 원천 → 3포트 체적실 → 부피 유량 원천 (실제 조건) → 고정 국부 조임 → 대기, 체적실 C → 질량 유량 원천 (일률 없음) → 대기, Cap, 무한 저항.
- 기준: MATLAB ode89 독립 기준해 (`gas_basic_reference.m`, RelTol 1e-13)와 같은 블록의 Simscape 모델 (`simscape_gas_basic.m`, ode15s RelTol 1e-10).
- 한계: 측정값의 4배를 유효 숫자 1개로 올린 값.

## 단위 테스트 (`packages/NuriNetwork/test/gas_basic.jl`)

1. 매개변수 검사 (c_p > Z R, 면적, B_lam 범위 등), 물성 충돌 오류.
2. 물성의 닫힌 식 (ρ, h, a, s, 로그 보호 구간).
3. 모든 부품이 든 망의 해석 야코비안과 중심 차분 (두 유량 방향, 막힘과 막히지 않음).
4. 정상 유량의 닫힌 식: 유동 저항, 막힌 국부 조임의 질량 유량 (r = 1e-6에서 포트 운동 에너지를 무시한 한계와 느슨한 허용 오차로 비교하고, 같은 식의 독립 1차원 풀이와도 비교. 한계: r → 0에서 T_R = 2T₀/(γ+1), p_R = p₀/(1 + γ/2), ṁ = C_d S_R ρ_R a_R. Simscape 식은 등엔트로피 노즐이 아니라 조임 안의 비압축 동압 회복을 쓴다), 질량 원천과 부피 센서.
5. 닫힌 체적실 (Q 입력): m = ρV, U = ρ u V가 Q 적분과 맞음 (적분기 허용 오차 수준).
6. G1, G2 독립 기준해 (rtol 1e-10).
7. 사례 파일 (`examples/system/gas_basic.toml`)과 API의 일치, 잘못된 값의 오류.
