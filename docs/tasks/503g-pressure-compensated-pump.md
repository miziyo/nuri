# 503g 압력 보상 펌프 (Pressure-Compensated Pump (IL))

## 목표

Simscape Fluids Pressure-Compensated Pump (IL)을 만든다.

## 식 (PC가 Simscape 블록에 압력·각속도를 강제한 탐침 기록으로 확인, 2026-12-23. 원본은 암호화 .sscp)

- 포트 (Simscape) LConn [X Y B], RConn [R C A]. 제어 압력은 p_X − p_Y (X, Y에는 유량이 없다).
- l = (p_X − p_Y − p_set)/p_range를 [0, 1]로 자르고 매끈 함수 σ (밸브판 오리피스와 같음)를 지난다.
- 용량 D = D_max − (D_max − D_min) σ(l).
- 유량·토크·손실은 Variable-Displacement Pump (IL)과 같다. 용량 문턱은 D_min/2다.
- displacement_dynamics를 켜면 제어 압력이 1차 지연 (tau)을 지난다 (정상 상태에서 시작). 아직 만들지 않았다.

## 구현

`pressure_compensated_pump.jl`: `PressureCompensatedPumpIL` (포트 A, B, R, C, X, Y)는 `VariableDisplacementPumpIL`을 안에 두고
용량만 제어 압력에서 구한다. 손실 방식은 해석, 효율 표, 손실 표. 입력 방식 두 가지와 용량 동특성은 미룬다.

## 시험 모델

대기 저장조 → 펌프 → 체적실 + 고정 국부 조임 → 대기. X는 출구 b, Y는 대기. 축은 120 + 80 sin(2πt) rad/s.
빠른 축에서 출구 압력이 설정값 근처에서 조절된다. P1 기본, P2 다른 매개변수, P3 손실 표.
기준해: 같은 회로 BDF rtol 1e-12 (블록 식은 탐침 기록으로 따로 확인).
