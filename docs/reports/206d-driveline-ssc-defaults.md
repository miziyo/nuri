# 206d 보고: Driveline `.ssc` 맞추기 3차

## 결과

| 시험 | 결과 |
|---|---|
| 스프링·감쇠기 S1~S12 | 24/24 통과. S11 오차 5.4e-9 (DOPRI5), 1.1e-8 (BDF). S12 1.6e-11, 8.6e-10 |
| 차체·타이어 V1~V5 | 10/10 통과 (출력에 N_R, N_F 더함) |
| 연결 C1~C4 | 8/8 통과 (C1은 |g| ≥ 1.5라 α = 1) |

## 바뀐 점

- 비선형 스프링·감쇠기 4종의 기본이 다항식이다. 예전 표 기본을 쓰던 모델은 `parameterization=:table`을 준다.
- `VehicleBody`의 출력은 예전 (N_F, N_R)에서 (V, N_R, N_F)로 바뀐다. 출력 번호로 잇던 모델은 고쳐야 한다.
- `TireMagicFormula`는 관성 없이 시작한다. 관성이 필요하면 `inertia=true`를 준다.
- `VariableRatioTransmission(; ratio_threshold=0.01, stiffness_N_m_rad=5e5, damping_N_m_s_rad=5e3)`.

## 남은 일

- Torque Converter 두 모드 표, Air Spring Load 표 (식 확인 뒤).
- Simscape CSV 비교 (PC 큐).
