# 200 Driveline 스프링·감쇠기

작업 폴더 `lib_driveline`의 첫 작업이다. 같은 힘 식 q = f(δ, w, u)에 특성 함수만 다른 블록 11개를 묶었다.

## 블록

| Simscape Driveline 블록 | Nuri | 식 |
|---|---|---|
| Nonlinear Rotational Spring | `NonlinearRotationalSpring` | τ = f(φ), 표의 구간 선형 함수 |
| Nonlinear Translational Spring | `NonlinearTranslationalSpring` | F = f(x) |
| Nonlinear Rotational Damper | `NonlinearRotationalDamper` | τ = f(ω) |
| Nonlinear Translational Damper | `NonlinearTranslationalDamper` | F = f(v) |
| Variable Rotational Spring | `VariableRotationalSpring` | τ = max(K, K_min) φ, K는 입력 |
| Variable Translational Spring | `VariableTranslationalSpring` | F = max(K, K_min) x |
| Variable Rotational Damper | `VariableRotationalDamper` | τ = max(D, D_min) ω |
| Variable Translational Damper | `VariableTranslationalDamper` | F = max(D, D_min) v |
| Torsional Spring-Damper | `TorsionalSpringDamper` | 백래시 b 밖에서 τ = k (φ ∓ b/2) + c ω, 안에서 0 |
| Rotational Damper | Foundation `RotationalDamper` | τ = D ω (같은 식) |
| Translational Damper | Foundation `TranslationalDamper` | F = D v (같은 식) |

포트 순서는 (B, F) 또는 (R, C)다. 상대 속도는 w = e₁ − e₂, 스프링 변형 δ는 dδ/dt = w로 적분한다.

## 식의 출처

`.ssc` 원본은 아직 클라우드에 없다 (PC 복사 대기). 이 작업의 식은 Simscape Driveline 문서에 적힌 블록 설명을
우리 기호로 다시 쓴 것이다. 표 함수는 구간 선형 보간과 `:linear`/`:nearest` 외삽을 지원한다.
`.ssc`를 받으면 매개변수화 선택지 (다항식 등)와 경계 처리 차이를 확인하고 고친다.

## 시험 모델 (`benchmarks/lib_driveline/springs_dampers_fixtures.jl`)

자유도 하나 (관성 또는 질량)가 시험 부품으로 기준에 묶인 모델 S1~S10이다.

- S1~S8: 비선형·가변 부품 8종. 가변 부품의 입력은 사인파이고 최솟값 아래로 내려간다 (자르기 검증).
- S9: 백래시 0.1 rad의 비틀림 스프링-감쇠기. S10: 백래시 0.

## 기준해

- S1~S8: 블록 코드와 따로 손으로 세운 식을 DOPRI5 (rtol 1e-12)로 기록 시각 사이마다 푼다.
- S9, S10: 구간 닫힌 해. 자유 구간은 등속, 접촉 구간은 감쇠 진동 ψ = w₀/ω_d e^(−ζω_n t) sin(ω_d t)이고
  접촉은 반주기 π/ω_d 뒤에 끝난다.

## 합격 기준

- DOPRI5와 BDF (rtol 1e-10)의 결과가 기준해와 상대 오차 1e-6 안에 든다.
- Simscape 기록 CSV가 생기면 상대 오차 1e-5 안에 든다 (CSV가 없으면 건너뛴다).
