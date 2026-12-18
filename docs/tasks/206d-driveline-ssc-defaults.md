# 206d Driveline `.ssc` 맞추기 3차

PC의 `.ssc` 원본 (공개 저장소에 올리지 않음)에서 받은 기본값과 식으로 기존 블록을 맞춘다.

## 범위

1. Nonlinear Rotational/Translational Spring, Damper: `.ssc` 기본 매개변수화는 다항식이다.
   `PolynomialCurve` (x ≥ 0에서 Σ pᵢ xⁱ, x < 0에서 대칭 또는 따로 준 계수)를 더하고 기본을 다항식으로 바꾼다.
   표 매개변수화는 `parameterization=:table`로 남긴다.
2. Vehicle Body: 출력을 `.ssc`처럼 (V, N_R, N_F) 셋으로 한다 (앞뒤 수직 하중).
3. Tire (Magic Formula): `.ssc` 기본은 관성 없음이다. `inertia=false`를 기본으로 한다.
4. Variable Ratio Transmission: `.ssc` 기본 강성 5e5, 감쇠 5e3과 |g| < 0.01에서 연결을 끊는 가중
   α = 3u² − 2u³를 쓴다. 예전 `minimum_ratio`는 `ratio_threshold`로 바뀐다.
5. 사인 원천: 부호는 이미 `.ssc`와 같다. 포트 대응 (R, C) = (F, B)를 문서에 적는다.

## 미룬 것

- Torque Converter 두 모드 (구동·역구동) 표와 역구동 전이 식: 역구동 쪽 식을 아직 확인하지 못했다.
- Air Spring Load 표 (높이·하중·감쇠): 높이 부호와 포트 방향을 아직 확인하지 못했다.

## 시험

- 단위 시험: `PolynomialCurve`, 가변비 변속 가중 α, 차체 출력 수, 타이어 부품 목록.
- 벤치: 스프링·감쇠기 S1~S12 (S11 다항식 회전 스프링, S12 다항식 병진 감쇠기), 차체·타이어 V1~V5,
  연결 C1~C4.
