# 409 — 유압 (H) 밸브 기본값 맞춤, 원격 제어 밸브, 힘 블록, 작동기, 서보 실린더 (10개)

## 범위

- Hydraulically Operated Remote Control Valve (H).
- Valve Hydraulic Force, Spool Orifice Hydraulic Force (H).
- Valve Actuator, Proportional and Servo-Valve Actuator, 2-Position Valve Actuator, 3-Position Valve Actuator (H),
  Multiposition Valve Actuator (Fluids).
- Double-Acting Servo Cylinder (H), Double-Acting Servo Valve Actuator (IL).
- 409a: 이미 만든 H 밸브 전부를 Simscape 기본값으로 맞춘다. 층류 전이는 압력비 방식 (B_lam 0.999)이 기본이고,
  임계 레이놀즈 수 방식은 `laminar_spec=:reynolds`로 고른다. 그 밖의 기본값은 PC의 매개변수표
  (`local/ssc/lib_fluid_valves_block_parameters.csv`, 저장소에 넣지 않음)를 따른다.
- 남은 것: Flow Divider, Flow Divider-Combiner (H), Thermostatic Expansion Valve (2P) → 410.

## 식의 출처

- H 블록은 보호 파일 (.sscp)이라 원문 식이 없다. 문서 식을 쓰고 PC의 Simscape R2026a로 값을 재서 맞췄다.
- 유압 오리피스: q = C_d S √(2/ρ) Δp/(Δp² + p_cr²)^(1/4).
  압력비: p_cr = ((p_A + p_B)/2 + p_atm)(1 − B_lam), 레이놀즈: p_cr = ρ/2 (Re_cr ν/(C_d D_H))².
- 원격 제어 밸브: 파일럿 압력 p_X로 면적이 선형 (열림 시작 압력 ~ 최대 압력), 상시 닫힘·열림.
- 유동력: F = −ε ρ q²/A cos θ, θ = 0.3663 + 0.8373 (1 − exp(−x/(1.848 δ))).
- 밸브 힘: F = T(Δp, x) 2차원 표 (쌍선형, 선형 외삽).
- 작동기: 포화 뒤 1차 지연, 2차 폐루프 τ y'' + y' = K sat(u − y), 위치 작동기의 멈춤·2차·직선 세 구간.
- 서보 실린더: 관성 없는 힘 평형 b v + F_s = A Δp − k x.

## 시험

- Simscape 수치 대조 (상대 오차 1e-6 ~ 2e-5): 오리피스 두 방식 Δp 8점, 원격 제어 밸브 12점, 유동력 24점,
  밸브 힘 4점, 작동기 계단 응답, 위치 작동기 켬·끔·중단, 서보 실린더 위치와 유량.
- 야코비안 차분 비교, 매개변수 검사.
