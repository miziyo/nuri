# 303d Electrical 회전 위치 센서

모두 회전자 R과 케이스 C의 상대 각도 θ를 상태로 두고 dθ/dt = ω_R − ω_C로 적분한다. 기계 포트에 토크를 주지 않는다.

| Simscape 블록 | Nuri | 식 |
|---|---|---|
| Resolver | `Resolver` | 동특성 없음: v_x = r cos(Nθ) v_p, v_y = r sin(Nθ) v_p, i_p = −(K_x i_x + K_y i_y). 동특성: 결합 인덕턴스 3×3 식 |
| Incremental Shaft Encoder | `IncrementalShaftEncoder` | A: sin(Nθ) > 0, B: −cos(Nθ) > 0, Z: (θ − θ_off) mod 2π ∈ (0, π/N). 높으면 V_a, 낮으면 0 V |
| Hall-Effect Rotary Encoder | `HallEffectRotaryEncoder` (`MagneticAngleSensor`, N = 1) | v_x = V_x0 + A_x cos θ, v_y = V_y0 + A_y cos(θ − π/2 + β) |
| Inductive Rotor Position Sensor | `InductiveRotorPositionSensor` | 위 식에서 Nθ와 + K sin θ |

각도 출력 선택지는 θ_out = atan2(v_y, v_x)다.

## 식의 출처와 가정

MathWorks 문서 페이지. 블록 원본은 암호화되어 있다. 문서에 없는 것은 아래처럼 정했고 Simscape 결과로 확인한다.
- Resolver 측정 임피던스 선택지: L = X/(2π f), M = r |R_p + jX_p|/(2π f) (2차 개방 전압비에서 구함).
- 엔코더의 낮은 전압은 0 V, 펄스 경계와 색인 펄스 위치는 위 식, 출력은 경계에서 오른쪽 극한이다.
- 각도 출력은 사분면을 구분하는 atan2다. 텀블링 계수 K는 전압 [V] 계수로 받는다.

## 시험 모델 (`benchmarks/lib_electrical/rotary_sensors_fixtures.jl`)

- R1: Resolver 동특성 없음 (N = 2), R2: Resolver 식 매개변수 직접 (기준해는 3×3 식 DOPRI5).
- R3: 엔코더 (N = 2, 색인 오프셋 0.3 rad). 모드 바뀜 15번.
- R4: Hall (전기 출력, 오프셋·직교 오차)과 Inductive (각도 출력, N = 2, K = 0.1).

## 합격 기준

- DOPRI5와 BDF (rtol 1e-10)의 결과가 기준해와 상대 오차 3e-8 안에 든다. R3의 모드 바뀜 수가 15다.
