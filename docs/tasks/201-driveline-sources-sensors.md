# 201 Driveline 원천과 일률 센서

사인 원천 4개, 잡음 원천 4개, 일률 센서 2개를 묶었다. 원천은 흐름량 원천 (토크, 힘)과 위치량 원천 (각속도, 속도)
두 식으로 나뉘고 신호 s(t)만 다르다.

## 블록

| Simscape Driveline 블록 | Nuri | 식 |
|---|---|---|
| Sinusoidal Torque Source | `SinusoidalTorqueSource` | τ = τ_b + τ_a sin(2π f t + φ) |
| Sinusoidal Force Source | `SinusoidalForceSource` | F = F_b + F_a sin(2π f t + φ) |
| Sinusoidal Rotational Velocity Source | `SinusoidalRotationalVelocitySource` | ω_R − ω_C = s(t), ∂F/∂t = −ds/dt |
| Sinusoidal Translational Velocity Source | `SinusoidalTranslationalVelocitySource` | v_R − v_C = s(t) |
| Torque Noise Source | `TorqueNoiseSource` | τ = n_k, k = ⌊t / T_s⌋ |
| Force Noise Source | `ForceNoiseSource` | F = n_k |
| Rotational Velocity Noise Source | `RotationalVelocityNoiseSource` | ω_R − ω_C = n_k |
| Translational Velocity Noise Source | `TranslationalVelocityNoiseSource` | v_R − v_C = n_k |
| Rotational Power Sensor | `RotationalPowerSensor` | ω_B = ω_F, P = τ ω |
| Translational Power Sensor | `TranslationalPowerSensor` | v_R = v_C, P = F v |

잡음 n_k는 정규 분포 (평균, 표준편차) 또는 균등 분포 (최소, 최대)다. 값은 씨앗과 k의 SplitMix64 해시로 정한다.
전역 난수 상태가 없고 같은 씨앗이면 같은 열이 나온다. 표본 경계는 감시 함수 g = t − (k+1) T_s의 사건으로 잡는다 (모드 = k).
MATLAB의 난수열과는 값이 다르므로 Simscape 비교는 사인 원천만 한다.

## 식의 출처

`.ssc` 원본 대기 중. 문서의 블록 설명을 우리 기호로 다시 썼다. `.ssc`를 받으면 잡음의 매개변수화
(전력 스펙트럼 밀도 선택지 등)와 부호를 확인한다.

## 시험 모델 (`benchmarks/lib_driveline/sources_sensors_fixtures.jl`)

P1~P8: 원천 → 일률 센서 → (결합 스프링 또는 감쇠기) → 관성 또는 질량 + 감쇠기 (+ 스프링).
출력은 몸체의 속도, 위치와 일률이다. 잡음의 표본 경계 (T_s = 0.0473 s, 0.0237 s)는 기록 시각과 겹치지 않는다.

## 기준해

손으로 세운 상태식 (ω_a, θ_a, δ_c)을 DOPRI5 (rtol 1e-12)로 기록 시각과 표본 경계를 합친 시각 사이마다 푼다.

## 합격 기준

- DOPRI5와 BDF (rtol 1e-10)가 기준해와 상대 오차 1e-7 안.
- Simscape CSV가 생기면 P1~P4가 상대 오차 1e-5 안.
