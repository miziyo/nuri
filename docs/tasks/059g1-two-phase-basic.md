# 059g1 — 2상 유체 (2P) 영역과 기본 블록 10개

묶음 8 (유체)의 여섯 번째 분야다. Codex 사용량 한도 (2026-12-19까지) 동안 검수 에이전트가 직접 구현한다 (사용자 결정 2026-12-14).
2상 유체 블록 16개를 넷으로 나눈다. 059g1은 영역, 물성, 기본 요소, 체적실, 센서 2개다.
059g2는 물성 센서 4개 (포화, 열역학, 수송, 건도)다. 059g3은 원천 2개 (Pressure Source, Flow Rate Source)다.
059h는 Pipe (2P)와 기계 변환기 2개다.

## 영역: 동반 절점 둘

| 절점 | 영역 | 위치량 | 흐름량 |
|---|---|---|---|
| 이름 그대로 (예: `n1`) | `TwoPhase` | 압력 p [Pa] | 질량 유량 ṁ [kg/s] |
| 이름 + `#U` | `TwoPhaseEnergy` | 비내부 에너지 u [J/kg] | 에너지 유량 Φ [W] |

- `ground`는 Absolute Reference (2P)다 (모든 위치량 0).
- 연결 묶음마다 2상 유체 물성 (`TwoPhaseFluid`)을 공유한다. 같은 묶음에 Two-Phase Fluid Properties (2P) 블록이 둘이면 오류다.
- 사용자 절점 이름은 `#U`로 끝날 수 없다.
- 공칭값: p 101325 Pa, u 1.5e6 J/kg.

## 물성

### 기본 표: 물 (공개 물성식, 059a 사용자 결정 A와 같은 방식)

Two-Phase Fluid Properties 블록이 받는 표를 공개 물성식으로 만든다 (`two_phase_water.jl`).
MathWorks 기본 표는 저장소에 넣지 않는다. Simscape 비교 모델에는 같은 표를 Two-Phase Fluid Properties 블록으로 넣는다 (`benchmarks/data/two_phase_water_tables.csv`).

| 표 | 식 |
|---|---|
| 액체 v, s, T | IAPWS-IF97 영역 1 (u에서 T를 뉴턴으로 푼다. 기울기 c_p − p v α) |
| 증기 v, s, T | IAPWS-IF97 영역 2 (같은 방법) |
| 포화 u_l(p), u_g(p) | IF97 영역 4 (포화 온도)에서 영역 1과 2의 u |
| ν, k | IAPWS 2008 점도식, IAPWS 2011 열전도도식 (임계 증강 항 포함) |
| Pr | ν c_p / (k v) |

- 압력 격자: 1 kPa부터 15 MPa까지 로그 등간격 60개. 모두 임계압력 (22.064 MPa) 아래다.
  그래서 Simscape의 임계 영역 자름 (`clipCriticalRegion`)은 실행되지 않는다.
- ũ 격자: 액체 −1…0 (25개), 증기 1…2 (25개). u_min = 0, u_max = 3.6 MJ/kg.
- 액체 칸: u = u_min + (ũ + 1)(u_l − u_min). 증기 칸: u = u_max + (ũ − 2)(u_max − u_g).
- 검증점: IF97 표 5, 15, 35, 36의 시험값과 1e-9 안. `iapws` 파이썬 꾸러미 (iapws 1.5.5, `local/`에서만)와 비교한 표 24점의 최대 상대 차이: v 1.8e-14, u 1e-12, s 7e-12, ν 7e-15, k 1.9e-8.

### 정규화 내부 에너지

ũ = (u − u_min)/(u_l − u_min) − 1 (u ≤ u_l), (u − u_max)/(u_max − u_g) + 2 (u ≥ u_g), (u − u_l)/(u_g − u_l) (그 사이).
u_l(p), u_g(p)는 p 격자의 선형 보간 (선형 외삽)이다.
액체 표와 증기 표를 한 격자 (ũ = −1…0, 1…2)로 이어 2차원 선형 보간한다. 그래서 0 < ũ < 1 (혼합물)은 포화 액체와 포화 증기 값의 선형 보간이다.

### 밀도 미분표

Simscape 함수 `densityDerivatives` (임계압력 아래 부분)를 Julia로 옮긴다 (`two_phase_density_derivatives.jl`).
ln p와 ũ에 대한 중심 차분으로 ∂ρ/∂ũ|ln p, ∂ρ/∂ln p|ũ를 구하고, 연쇄 법칙으로 ∂ρ/∂u|p, ∂ρ/∂p|u로 바꾼다.
혼합물 표는 ũ_mix = 0…1의 50개 등간격 격자다. MATLAB 함수와 같은 물 표에서 비교한 최대 상대 차이: 증기와 혼합물 5e-15, 액체 ∂ρ/∂u 5e-13, 액체 ∂ρ/∂p 8e-9 (입력 반올림에 민감한 값이다).

### 기본값과 매개변수

p_crit 22.064 MPa, p_atm 101325 Pa, q_rev 0.01 Pa (흐름 뒤집힘 압력 척도), 전환 폭 0.1.
사용자는 Two-Phase Fluid Properties (2P) 블록으로 표와 스칼라를 바꾼다.

## 포트 대류 (Simscape R2026a와 같음)

포트 단면적 S. ṁ은 부품으로 들어가는 방향이 양이다. 부품이 ht_I를 정한다.

- 들어오는 상태 (절점): v_in = v(ũ(u, p), p), ht_in = u + p v_in + v_in |v_in| (ṁ/S)²/2.
- G² = q_rev S² / (2 v(ũ = 0.5, p)) (끝값 외삽), M = √(ṁ² + 4G²).
- Φ = (M + ṁ)/2 · ht_in − (M − ṁ)/2 · ht_I.
- 나가는 상태 미지수가 없다.

## 블록

| Simscape 블록 | Nuri 타입 | 사례 파일 type | 내부 미지수 |
|---|---|---|---|
| Two-Phase Fluid Properties (2P) | `TwoPhaseFluidProperties2P` | `two_phase_fluid_properties_2p` | 없음 |
| Absolute Reference (2P) | 절점 `ground` | — | — |
| Reservoir (2P) | `Reservoir2P` | `reservoir_2p` | ṁ, Φ |
| Cap (2P) | `Cap2P` | `cap_2p` | 없음 |
| Infinite Flow Resistance (2P) | `InfiniteFlowResistance2P` | `infinite_flow_resistance_2p` | 없음 |
| Flow Resistance (2P) | `FlowResistance2P` | `flow_resistance_2p` | ṁ, Φ_A, Φ_B, ht_I |
| Local Restriction (2P) | `LocalRestriction2P` | `local_restriction_2p` | ṁ, Φ_A, Φ_B, ht_I |
| Constant Volume Chamber (2P) | `ConstantVolumeChamber2P` | `constant_volume_chamber_2p` | 포트마다 ṁ, Φ; Q. 상태 p_I, u_I, ρ_c |
| Pressure, Temperature & Internal Energy Sensor (2P) | `PressureInternalEnergySensor2P` | `pressure_internal_energy_sensor_2p` | 없음 |
| Flow Rate Sensor (2P) | `FlowRateSensor2P` | `flow_rate_sensor_2p` | ṁ, Φ |

식은 각 타입의 docstring에 있다. 요점:

- 저장조: 압력은 대기압 또는 지정값이다. 에너지 지정 7가지: 온도, 건도, 기공률, 엔탈피, 내부 에너지, 과냉도, 과열도. 모두 상수다.
  온도는 p에서 액체 열과 증기 열의 T(ũ)를 거꾸로 읽는다 (두 포화 온도 사이는 선형). 과냉도·과열도는 포화 온도에서 뺀·더한 온도를 같은 방법으로 읽는다.
  기공률 α는 x = (α/v_g)/((1 − α)/v_l + α/v_g). 엔탈피는 h(ũ) = u(ũ) + p v(ũ)를 거꾸로 읽는다 (Simscape `internal_energy` 함수와 같음).
  ht_I = u_I + p_I v_I + (v_I ṁ/S)²/2.
- 유동 저항: v_nom > 0이면 p_A − p_B = K₁ ṁ √((ṁ v_in)² + (ṁ_lam v̄)²), 아니면 K₂ ṁ √(ṁ² + ṁ_lam²).
  v_in은 들어오는 쪽 절점의 비체적 (끝값 외삽), v̄는 두 절점의 평균. 식을 ṁ에 대해 푼 꼴 (`inverse_quadratic_value`)로 둔다. 흐름 방향은 Δp의 부호로 고른다 (Simscape는 ṁ의 부호. 해에서는 같다).
  두 포트 대류가 ht_I를 함께 쓰고 Φ_A + Φ_B = 0이다.
- 국부 조임: 압력 손실 모델은 Bernoulli만이다. p_A − p_B = ½ (ṁ/(C_d S_R)) w (1 − r²) PLR, w = √((ṁ v_in/(C_d S_R))² + w_lam²), w_lam² = 2 Δp_lam |v_A + v_B|/2.
  유동 저항과 같이 ṁ에 대해 푼 꼴로 둔다. 면적은 고정 또는 입력 (min_area, max_area로 자름)이다.
- 체적실: 포트 1~4와 열 포트 H (T_H = T(ũ_I, p_I)).
  질량: dm/dt = Σṁ, m = ρ_c V.
  에너지: m du_I/dt + Σṁ u_I = ΣΦ + Q_H.
  압력: (∂ρ/∂p ṗ + ∂ρ/∂u u̇) V = Σṁ + (m − V/v_I)/τ.
  ∂ρ/∂p, ∂ρ/∂u는 액체·혼합물·증기 표를 blend (ũ 0~0.1, 0.9~1)로 잇는다.
  포트마다 ht_I = u_I + p_I V/m + (ṁ V/(m S))²/2.
  시작값: p와 에너지 지정 5가지 (온도, 건도, 기공률, 엔탈피, 내부 에너지). ρ_c(0) = 1/v(시작 상태).
- 센서: 압력·온도·내부 에너지 센서는 절대·계기·차이 압력, 온도, 내부 에너지 (차이 모드에서 A − B). 유량 센서는 ṁ, 부피 유량 ṁ v (A 절점), Φ. 출력 순서는 블록에서 켠 순서다.

## 범위 밖 (옵션 목록에 추가)

임계압력 위 표 (초임계 영역과 `clipCriticalRegion`), 저장조의 압력·에너지 입력과 응축·증발 온도 지정, 국부 조임의 제어 체적 압력 손실 모델, 물성 범위 검사 모드.

## 벤치마크 (`benchmarks/bench_two_phase_basic.jl`)

- TP1 (끓음): 과냉 액체 저장조 (2 MPa, 480 K) → 가변 국부 조임 (면적 입력) → 2포트 체적실 (1.3e5 Pa, 건도 0.2, 열 저항으로 열 질량) → 유동 저항 (K₂) → 유량 센서 (ṁ, V̇, Φ) → 대기 저장조.
  액체가 조임에서 끓어 체적실은 건도 0.17~0.2의 혼합물에 머문다. 체적실 B 절점에 막음, 대기 절점과 입구 절점 사이에 무한 저항. 센서: n1 (압력, 온도, 내부 에너지), n0–n2 차이, n0 계기 압력.
- TP2 (응축): 과열 증기 저장조 (3e5 Pa, 과열 20 K) → 고정 국부 조임 → 3포트 체적실 (2.5e5 Pa, 425 K, 열 저항으로 온도 원천 300~380 K) → B: 유동 저항 (v_nom) → 유량 센서 → 대기 저장조 (엔탈피 지정).
  C: 유동 저항 → 저장조 (1.5e5 Pa, 기공률 0.95). 체적실 증기가 응축해 혼합물이 되고, C 경로의 흐름이 뒤집힌다.
- 기준: MATLAB ode89 독립 기준해 (`two_phase_basic_reference.m`, RelTol 1e-13)와 같은 블록의 Simscape 모델 (`simscape_two_phase_basic.m`, ode15s RelTol 1e-10). 두 모델 모두 Nuri 물 표를 쓴다.
- 한계: 측정값의 4배를 유효 숫자 1개로 올린 값.

## 단위 테스트 (`packages/NuriNetwork/test/two_phase_basic.jl`)

1. IAPWS-IF97 시험값 (영역 1, 2, 포화선).
2. 물 물성표: 포화 열과 칸 하나의 IF97 값, Pr 식.
3. 밀도 미분표: 혼합물 해석식, MATLAB `densityDerivatives`를 같은 표로 계산한 값 (`benchmarks/data/two_phase_density_derivatives_matlab.csv`), 전환 폭의 연속.
4. 정규화 내부 에너지 왕복과 시작 에너지 지정 5가지.
5. 매개변수 검사, `#U` 절점 이름 오류.
6. 부품 야코비안 (두 유량 방향, 액체–혼합물과 증기).
7. 닫힌 체적실 (Q 입력): 막은 포트에서 u_n + p v(u_n) = u₀ + Q t/m + p V/m.
8. Simscape 정적 기록 P1: 저장조 10개 (에너지 지정 7가지, 대기압)와 막은 체적실 5개 (시작 지정 5가지)의 온도와 내부 에너지가 반올림 수준에서 같음.
9. TP1, TP2 독립 기준해 (rtol 1e-10).
10. 사례 파일 (`examples/system/two_phase_basic.toml`, TP2)과 API의 일치, 잘못된 값의 오류, 사례 파일의 표 행렬 입력.
