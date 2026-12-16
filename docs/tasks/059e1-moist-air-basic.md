# 059e1 — 습공기 (MA) 영역과 기본 블록 10개

묶음 8 (유체)의 다섯 번째 작업이다. Codex 사용량 한도 (2026-12-19까지) 동안 검수 에이전트가 직접 구현한다 (사용자 결정 2026-12-14).
습공기 블록 22개를 셋으로 나눈다. 059e1은 영역, 물성, 기본 요소, 체적실 (응결 포함), 센서 2개다.
059e2는 원천 4개, Moisture Separator, 나머지 센서 4개다. 059f는 Pipe (MA)와 기계 변환기 2개다.

## 영역: 동반 절점 셋

| 절점 | 영역 | 위치량 | 흐름량 |
|---|---|---|---|
| 이름 그대로 (예: `n1`) | `MoistAir` | 압력 p [Pa] | 질량 유량 ṁ [kg/s] |
| 이름 + `#T` | `MoistAirEnergy` | 온도 T [K] | 에너지 유량 Φ [W] |
| 이름 + `#W` | `MoistAirWater` | 비습도 x_w [-] (수증기 질량 분율) | 수증기 질량 유량 ṁ_w [kg/s] |

- `ground`는 Absolute Reference (MA)다 (모든 위치량 0).
- 연결 묶음마다 습공기 물성 (`MoistAirProperties`)을 공유한다. 같은 묶음에 Moist Air Properties (MA) 블록이 둘이면 오류다.
- Simscape 영역에는 미량 기체 질량 분율 x_g와 물방울 질량비 r_d도 있다. 기본 사양 (미량 기체 없음, 물방울 없음)에서는 두 값이 모든 곳에서 0이고 다른 식에 들어가지 않는다. Nuri는 이 두 절점을 만들지 않는다.
  이유: 범위다 (사용자 결정 2026-12-13 "기본 형태 먼저"). 미량 기체 추적과 물방울은 옵션 목록 ⑯으로 보낸다.

## 물성

### 원자료와 기본 표 (공개 물성식, 059a 사용자 결정 A와 같은 방식)

Moist Air Properties 블록이 받는 원자료 9개를 공개 물성식으로 만든다 (`moist_air_tables.jl`).
MathWorks 기본 표는 저장소에 넣지 않는다. Simscape 비교 모델에는 같은 원자료를 Moist Air Properties 블록으로 넣는다.

| 원자료 | 식 |
|---|---|
| p_ws | 0 °C 이상: IAPWS SR1-86 포화 증기압. 0 °C 아래: IAPWS R14-08 얼음 승화압 |
| h_w_vap | 0 °C 이상: SR1-86의 h″ − h′ = T dp/dT (1/ρ″ − 1/ρ′). 0 °C 아래: 승화 잠열 R_w T² d ln p_subl/dT (이상기체, 얼음 부피 무시) |
| h_a | 건공기 이상기체 (Lemmon 외 2000) |
| h_w | 수증기 이상기체 (IAPWS-95 이상기체 부분) |
| μ_a, k_a | 건공기 희박 기체 (Lemmon, Jacobsen 2004) |
| μ_w, k_w | 수증기 희박 기체 (IAPWS 2008 점도, 2011 열전도도의 0 밀도 항) |

- 온도 격자: −60 °C부터 350 °C까지 5 K 간격, 그리고 −1 °C 절점. 0 °C 절점은 물 가지다. 그래서 h_w_vap의 융해 잠열 계단 (약 335 kJ/kg)은 −1 °C와 0 °C 사이에 있다. 벤치마크 궤적은 이 칸을 지나지 않는다.
- 검증점: p_ws(273.16 K) = 611.657 Pa, p_ws(373.1243 K) = 101325 Pa, p_subl(230 K) = 8.94735 Pa, h″ − h′ = 2500.5 kJ/kg (273.16 K), 2256.65 kJ/kg (373.1243 K). c_p,a(300 K) ≈ 1005 J/(kg·K), c_p,w(300 K) ≈ 1865 J/(kg·K).
- MathWorks 기본 표와의 큰 차이 검사 (`local/`에서만): p_ws, h_w_vap는 1e-4 안, h_a는 0.3 kJ/kg 안이다. h_w는 100 °C 위에서 최대 9.5 kJ/kg 다르다 (MathWorks 표는 이상기체가 아님). μ_w, k_w는 −56 °C에서 10 %, 8 % 다르다. 차이를 맞추려고 식이나 격자를 고치지 않는다.

### 파생 표 (Moist Air Properties 블록 식과 같음)

T_ref = 0 °C에서 선형 보간한 h_a_ref, h_w_ref를 빼서 h_a, h_w를 0 °C 기준으로 둔다 (h_w_vap는 그대로).
c_p = finiteDifference(h, T): 양 끝은 한쪽 1차 차분, 안쪽은 불균등 3점 중심 차분 (c₋ = −Δ₊/(Δ₋(Δ₋+Δ₊)), c₀ = (Δ₊ − Δ₋)/(Δ₋Δ₊), c₊ = Δ₋/(Δ₊(Δ₋+Δ₊))).
Pr = c_p μ/k. 물방울이 없으므로 c_p,d = c_p,w다.
기준 스칼라: ρ_a,atm = p_atm/(R_a T_atm), c_p,a,atm, k_a,atm = T_atm에서 보간 (끝 밖은 끝값).

### 조회와 혼합

- h, h_w_vap, ln p_ws는 선형 보간과 선형 외삽, c_p는 선형 보간과 끝값 외삽이다 (Simscape `tablelookup`과 같음).
- 혼합: C = (1 − x̂) C_a + x̂ C_w, x̂ = clamp(x_w, 0, 1). R = (1 − x̂) R_a + x̂ R_w.
- 격자 절점마다 h(T)의 기울기가 끊긴다. Simscape도 사건 없이 지난다. Nuri도 사건 없이 지난다. 독립 기준해도 사건 없이 ode89의 걸음 조절 (RelTol 1e-13)로 지난다.
- 야코비안: 표 조회를 LocalDual에 그대로 적용한다 (칸 안에서 h = h_i + s (T − T_i)이므로 기울기는 칸 기울기 s다). 식에 c_p가 나오는 곳은 c_p 표를 쓴다 (h의 칸 기울기와 다르다).

### 기본값과 매개변수

R_a 287.047, R_w 461.523 J/(kg·K), D_w 25 mm²/s, p_min 1 kPa, p_max ∞, T_min −56.55 °C, T_max 350 °C, p_atm 101325 Pa, T_atm 20 °C. 사용자는 Moist Air Properties (MA) 블록으로 원자료 9개와 스칼라를 바꾼다.

### 질량 분율 계산 (`mass_fractions`, 미량 기체 없음)

p_ws_ratio = exp(ln p − ln p_ws(T)), y_ws = min(RH_ws/p_ws_ratio, 1), x_ws = y_ws R_a/(R_w + y_ws (R_a − R_w)).
습도 지정 5가지: 상대 습도 RH (y_w = RH/p_ws_ratio), 몰분율 y_w, 비습도 x_w, 습도비 HR (x_ag = 1/(1 + HR)의 지수 보호), 습구 온도 T_w (단열 포화 식).
y_w 쪽: x_w = y R_a/(R_w + y (R_a − R_w)), y = clamp(y_w, 0, y_ws). x_w 쪽: min(clamp(x_w, 0, 1), x_ws). 식은 ssc와 같다.

## 포트 대류 (Simscape R2026a와 같음)

포트 단면적 S, 길이 척도 L = √(4S/π). ṁ은 부품으로 들어가는 방향이 양이다. 부품이 ht_I와 x_w,I를 정한다.

- 들어오는 상태 (절점): R_in = R(x_w), h_in = h(T, x_w), ht_in = h_in + (R_in T/p)|R_in T/p|(ṁ/S)²/2.
- G_th = k_a,atm/c_p,a,atm · S/L, G_w = D_w ρ_a,atm S/L, M_th = √(ṁ² + 4G_th²), M_w = √(ṁ² + 4G_w²).
- Φ = (M_th + ṁ)/2 · ht_in − (M_th − ṁ)/2 · ht_I.
- ṁ_w = (M_w + ṁ)/2 · x_w,in − (M_w − ṁ)/2 · x_w,I.
- 기체 영역과 달리 나가는 온도 미지수가 없다.

## 블록

| Simscape 블록 | Nuri 타입 | 사례 파일 type | 내부 미지수 |
|---|---|---|---|
| Moist Air Properties (MA) | `MoistAirPropertiesMA` | `moist_air_properties_ma` | 없음 |
| Absolute Reference (MA) | 절점 `ground` | — | — |
| Reservoir (MA) | `ReservoirMA` | `reservoir_ma` | ṁ, Φ, ṁ_w |
| Cap (MA) | `CapMA` | `cap_ma` | 없음 |
| Infinite Flow Resistance (MA) | `InfiniteFlowResistanceMA` | `infinite_flow_resistance_ma` | 없음 (식 없음: 유량 0, Simscape도 양쪽 상태를 같게 두지 않음) |
| Flow Resistance (MA) | `FlowResistanceMA` | `flow_resistance_ma` | ṁ, Φ, ṁ_w, ht_I, x_w,I |
| Local Restriction (MA) | `LocalRestrictionMA` | `local_restriction_ma` | ṁ, Φ, ṁ_w, ht_I, x_w,I, p_R, T_R, T_A, T_B |
| Constant Volume Chamber (MA) | `ConstantVolumeChamberMA` | `constant_volume_chamber_ma` | 포트마다 ṁ, Φ, ṁ_w; Q. 상태 p_I, T_I, x_w,I |
| Pressure & Temperature Sensor (MA) | `PressureTemperatureSensorMA` | `pressure_temperature_sensor_ma` | 없음 |
| Flow Rate Sensor (MA) | `FlowRateSensorMA` | `flow_rate_sensor_ma` | ṁ, Φ, ṁ_w |

식은 각 타입의 docstring에 있다. 요점:

- 저장조: p_I = clamp(p_set, p_min, p_max), T_I = clamp(T_set, T_min, T_max), x_w,I = mass_fractions(…), ht_I = h_I + (R_I T_I/p_I)|R_I T_I/p_I|(ṁ/S)²/2. 압력, 온도, 습도 (지정 방식의 값)는 상수 또는 입력이다. 입력 순서는 (압력, 온도, 습도)다.
- 유동 저항: ρ_nom > 0이면 p_A − p_B = K₁ ṁ √((ṁ v_in)² + (ṁ_lam v̄)²), 아니면 K₂ ṁ √(ṁ² + ṁ_lam²). v = R T/p는 들어오는 쪽 절점 값, v̄는 두 절점의 평균. 두 포트 대류가 ht_I와 x_w,I를 함께 쓰고 Φ_A + Φ_B = 0, ṁ_w,A + ṁ_w,B = 0이다.
- 국부 조임: ssc 식과 같다. x_w = x_w,I (A 쪽 대류의 값), K_dp = blend(Δp_lam K_lam, Δp K_tur, 0, Δp_lam, |Δp|), ṁ_un = C_d Δp S_R √|2ρ_R/K_dp|, ṁ_ch = C_d S_R √(p_R² γ_R/(R T_R)), γ_R = c_p,R/(c_p,R − R),
  ṁ = blend(ṁ_un, ±ṁ_ch, 0.95 ṁ_ch, ṁ_ch, |ṁ_un|), p_R = p_in − Δp_in,R, 전엔탈피 식 셋 ht_I = h(T_A) + …, h(T_B) + …, h(T_R) + …. 엔탈피 꼴 식은 c_p,a,atm으로 나누어 행 단위를 K로 둔다.
- 체적실: 포트 1~4와 열 포트 H. 습기 원천은 "없음"만 (원천은 059e2).
  응결: x_ws,I = R_a/(R_a + R_w (p_ws_ratio/RH_ws − 1)) (p_ws_ratio ≥ RH_ws), 아니면 1. ṁ_cond = blend(0, x_w − x_ws, 0, 0.01 x_ws, x_w − x_ws) ρ V/τ_cond.
  ṁ_tot = Σṁ − ṁ_cond, ṁ_w,tot = Σṁ_w − ṁ_cond, Φ_tot = ΣΦ + Q_H − ṁ_cond h_d (h_d = h_w − h_w_vap).
  질량: (ṗ − Ṫ p/T) V/(R T) − R_a/R ṁ_tot + (R_a − R_w)/R ṁ_w,tot = 0.
  에너지: Ṫ (c_p/R − 1) p V/T + u_a ṁ_tot + (u_w − u_a) ṁ_w,tot = Φ_tot.
  습도: ẋ_w ρ V + x_w ṁ_tot = ṁ_w,tot.
  포트마다 ht_I = h_I + (R_I T_I/p_I)|R_I T_I/p_I|(ṁ/S)²/2, x_w,I = clamp(x_w, 0, 1).
  출력 W = ṁ_cond (응결수 유량), F = [p, T, RH, x_w, y_w, HR, 0, 0, 0] (x_g, y_g, r_d는 0).
  시작값: p, T, 습도 지정 5가지.
- 센서: 압력·온도 센서는 절대·계기·차이 압력과 온도 (차이 모드에서 T_A − T_B). 유량 센서는 ṁ, 부피 유량 (실제 조건 ṁ R T/p, 표준 조건 ṁ/ρ_std), Φ, ṁ_w. 출력 순서는 블록에서 켠 순서다.

## 범위 밖 (옵션 목록 ⑯에 추가)

미량 기체 (추적 안 함·분율 추적·물성 추적), 물방울 (`enable_droplets`, 증발, 끌려가는 응결수 비율), 체적실의 내부 습기·미량 기체 원천 (상수·입력), 미량 기체와 물방울 입력 (저장조), 물성 범위 검사 모드와 입력 범위 검사 모드.

## 벤치마크 (`benchmarks/bench_moist_air_basic.jl`)

- MA1 (흐름 뒤집힘, 포화 없음): 입력 저장조 (p, T, RH 입력. 압력 위상 0.2 rad로 흐름이 뒤집히는 시각을 출력 시각에서 뗀다) → 유량 센서 → 가변 국부 조임 → 3포트 체적실 (열 저항으로 열 질량) → 유동 저항 (K₂) → 대기 저장조 (x_w 지정). 체적실 C → 유동 저항 (K₁, ρ_nom > 0) → 저장조 (지정 p, T, HR 지정). C 절점에 막음, HR 저장조 절점과 입력 절점 사이에 무한 저항. 압력·온도 센서 셋 (절대, 차이, 계기).
- MA2 (응결): Moist Air Properties 블록 (p_atm, D_w를 바꿈). 저장조 (습구 온도 지정, 유입 쪽) → 고정 국부 조임 → 2포트 체적실 (열 저항으로 온도 원천, 입력 사인으로 냉각 뒤 가열) → 유동 저항 → 저장조 (몰분율 지정). 응결이 시작하고 멈춘다.
- 기준: MATLAB ode89 독립 기준해 (`moist_air_basic_reference.m`, RelTol 1e-13)와 같은 블록의 Simscape 모델 (`simscape_moist_air_basic.m`, ode15s RelTol 1e-10). 두 모델 모두 Moist Air Properties 블록에 Nuri 원자료 표 (`benchmarks/data/moist_air_tables.csv`)를 넣는다.
- 한계: 측정값의 4배를 유효 숫자 1개로 올린 값.

## 단위 테스트 (`packages/NuriNetwork/test/moist_air_basic.jl`)

1. 물성식 검증점 (위 표), 0 °C 계단, 파생 표의 블록 식 (손 계산 3점).
2. 매개변수 검사와 물성 충돌 오류.
3. mass_fractions의 습도 지정 5가지가 같은 상태에서 같은 x_w를 줌 (RH ↔ y_w ↔ x_w ↔ HR ↔ T_w 왕복). 유량 0인 저장조 8개의 Simscape 기록 (P1: 지정 5가지, RH_ws < 1, 얼음 가지)과 반올림 수준에서 같음.
4. 모든 부품의 해석 야코비안과 중심 차분 (두 유량 방향, 막힘과 막히지 않음). 응결은 상태 미분 (`state_derivatives!`)에만 있어 이 검사의 대상이 아니다. 응결은 6과 MA2가 검사한다.
5. 닫힌 체적실 (Q 입력, 응결 없음): 건공기 질량 ρ(1 − x_w)V, 수증기 질량 ρ x_w V, 내부 에너지가 Q 적분과 맞음.
6. 닫힌 체적실 냉각: 응결 후 x_w가 x_ws(T)에 붙음 (상대 오차 0.01 x_ws 안), 응결 질량 ∫W dt = 수증기 질량 감소.
7. MA1, MA2 독립 기준해 (rtol 1e-10).
8. 사례 파일 (`examples/system/moist_air_basic.toml`)과 API의 일치, 잘못된 값의 오류.
