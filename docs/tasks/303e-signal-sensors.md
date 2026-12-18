# 303e Electrical 신호형 센서

| Simscape 블록 | Nuri | 식 |
|---|---|---|
| PS Sensor | `PSSensor` | Y = max(min(A U + B, Y_max), Y_min). 전압, 전류 (+ 포트로 공급), 저항 출력 |
| Gyro | `Gyro` (`RateVoltageSensor`) | V = clamp(V₀ + S ω_R, V_min, V_max), 선택: 1차 지연 (τ = 1/(2π f_b)) |
| Accelerometer | `Accelerometer` | V = clamp(V₀ + S a_f, V_min, V_max), a_f = (v_R − w)/τ, dw/dt = a_f |
| Proximity Sensor | `ProximitySensor` | Z < Z_c(R)이면 감지 (표 선형 보간). N.O./N.C. 접점 R_closed, G_open |

Accelerometer의 1차 지연은 상태 w (속도의 지연값)로 쓴다. 그러면 a_f가 dA_f/dt = (a − a_f)/τ를 만족하고
속도의 시간 미분을 쓰지 않는다.

## 하지 않은 것

- Accelerometer의 "No dynamics"와 PWM 출력. 회로망이 절점 속도의 시간 미분을 주지 않는다 (공통 코드 일).
  지금은 dynamics가 없으면 오류를 낸다.

## 식의 출처와 가정

MathWorks 문서 페이지. Gyro, Accelerometer, Proximity Sensor 문서에는 식이 없고 말로 된 설명만 있다.
포화 뒤가 아니라 측정량에 지연을 거는 것, 감지 곡선 밖은 끝값, 경계 비교 (Z < Z_c)는 가정이다. Simscape 결과로 확인한다.

## 시험 모델 (`benchmarks/lib_electrical/signal_sensors_fixtures.jl`)

- S1: PS Sensor 세 종류, 입력 3 sin(2π t) (두 포화를 지남).
- S2: Gyro 동특성 없음과 2 Hz, ω = 200 sin(2π t) deg/s.
- S3: Accelerometer 5 Hz, a = 20 cos(2π t) m/s².
- S4: Proximity Sensor N.O.와 N.C., R = 30 cos(2π t) mm, Z = 6 mm. 감지 바뀜 8번.

## 합격 기준

- DOPRI5와 BDF (rtol 1e-10)의 결과가 기준해와 상대 오차 1e-8 안에 든다. S4의 모드 바뀜 수가 8이다.
