# 310d Electrical 스테핑 전동기 (Stepper Motor, Unipolar Stepper Motor)

| Simscape 블록 | Nuri | 포트 |
|---|---|---|
| Stepper Motor | `StepperMotor` | A+, A−, B+, B−, C, R |
| Unipolar Stepper Motor | `UnipolarStepperMotor` | A+, A0, A−, B+, B0, B−, C, R |

## 식 (MathWorks 문서, Stepping 방식)

- e_A = −K_m ω sin(N_r θ), e_B = K_m ω cos(N_r θ), N_r = (π/2)/(전 걸음 각).
- L di/dt = v − R i − e (권선마다).
- T_e = −K_m (i_A − e_A/R_m) sin(N_r θ) + K_m (i_B − e_B/R_m) cos(N_r θ) − T_d sin(4 N_r θ).
- J dω/dt + B ω = T_e (+ 포트 토크), dθ/dt = ω.
- 단극: 반 권선 X → X0, e_A− = −e_A+, 토크 식은 i_A+ − i_A−, e_A+ − e_A−.

## 가정과 제한

- 단극 반 권선 결합 계수는 0만 받는다 (문서에 결합 식이 없다).
- 처음 각속도는 rad/s로 준다.

빠진 선택지: Averaged 방식, 열 포트, 단극 반 권선 결합.

## 시험 모델 (`benchmarks/lib_electrical/stepper_motors_fixtures.jl`)

S1 기본값 미세 걸음 2 Hz, S2 멈춤 토크 + 철손 + 5 Hz, S3 단극 (중간 탭 접지). 기준해는 문서 식 (DOPRI5 rtol 1e-12).

## 합격 기준

- DOPRI5와 BDF (rtol 1e-10)가 기준해와 상대 오차 1e-7 안. 단위 시험의 DOPRI5는 1e-8 안.
