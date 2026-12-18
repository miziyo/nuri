# 204 Driveline 엔진, 프로펠러, 풍력 터빈 (1차)

## 블록

| Simscape Driveline 블록 | Nuri | 식 |
|---|---|---|
| Generic Engine | `GenericEngine` | τ = T P(Ω)/Ω, P = P_max (p₁ w + p₂ w² − p₃ w³), w = Ω/Ω₀, 운전 범위 밖 0. 연료 소비율 출력 |
| Aerodynamic Propeller | `AerodynamicPropeller` | F = C_T(J) ρ n² D⁴, Q = C_P(J)/(2π) ρ n² D⁵, J = V/(n D) |
| Marine Propeller | `MarinePropeller` | F = K_T(J) ρ n² D⁴, Q = K_Q(J) ρ n² D⁵ (첫 사분면 표) |
| Wind Turbine | `WindTurbine` | τ = ½ ρ π R³ V² C_Q(λ), C_Q = C_P/λ, λ = Ω R/V (피치각 고정) |

뒤로 미룬 블록 (`.ssc` 확인 뒤): Motor & Drive (System-Level), Piston, Piston Engine, Spark Ignition Engine,
엔진 부품 5개 (Air Intake, Crankshaft, Exhaust Manifold Thermal, Ignition Trigger, SI Combustion Cylinder).

## 식의 출처

`.ssc` 원본 대기 중. 문서의 정규화 다항식 (불꽃 점화 1, 1, 1 / 디젤 0.6526, 1.6948, 1.3474)과 프로펠러·풍력 표준식을
우리 기호로 다시 썼다. 엔진 시간 지연, 연료 소비 표, 선박 프로펠러 4사분면 표, 풍력 피치각은 아직 없다.

## 시험 모델 (`benchmarks/lib_driveline/engines_fixtures.jl`)

- E1: 스로틀 0.5 엔진 → 관성 + 부하.
- E2: 고정 축 속도 공기 프로펠러 → 기체 가속.
- E3: 토크 → 축 관성 → 선박 프로펠러 → 선체 (축과 선체 연성).
- E4: 바람 10 m/s → 풍력 터빈 → 회전자 + 발전기 부하.

## 기준해

손으로 세운 상태식을 DOPRI5 (rtol 1e-12)로 기록 시각 사이마다 푼다.

## 합격 기준

DOPRI5와 BDF (rtol 1e-10)가 기준해와 상대 오차 1e-7 안. 해석 편미분이 중심 차분과 rtol 1e-5 안.
