# 502i Air Muscle Actuator (G)

## 목표

Simscape Fluids Air Muscle Actuator (G)를 만든다 (망 신축 Inelastic).

## 식 (PC가 Simscape 블록에 압력과 길이를 강제로 준 기록 30점으로 확인, 힘 차이 3e-13 N, 2026-12-23)

l* = 망 길이 (braid_length_nom 0.65 m), n = 감은 수 (turn_count 4.7), t = 관 두께 (t_k 0.75 mm), L = 근육 길이.

- D0 = l*/(nπ), D = √(l*² − L²)/(nπ), V = π D² L/4 = (l*² − L²) L/(4πn²) (두께를 빼지 않음, p와 무관).
- s = √(1 − L²/l*²), F = (p − p_env) {l*²/(4πn²)(3L²/l*² − 1) + π [D0 t (2s − 1/s) − t²]}. F > 0이면 두 끝 (R, C)을 당긴다.
- L < l*/√3이면 F = 0, p < p_env이면 F = 0.
- 정지 장치: L < l*/√3, L > l* cos 20°에서 braid_stiff (1e6 N/m) × 침투 + braid_damp (1e4 N·s/m) × dL/dt.
- 기체 쪽은 Foundation Translational Mechanical Converter (G)와 같다 (질량·에너지, 포트 A 대류, 열 포트 T_H = T).
- 점검: L 0.48 m에서 V 3.321720007e-4 m³, 0.4 MPa에서 F 284.4159324 N.

Simscape 포트 LConn [A C H], RConn [R]. Nuri 포트 순서 (A, A 에너지, R, C, H).

## 구현

`AirMuscleActuatorG` (`lib_fluid_systems/air_muscle.jl`). 상태 [p, T, L], dL/dt = v_R − v_C.

## 추정

1. 정지 장치의 감쇠는 침투하는 동안만 켠다 (Translational Hard Stop의 full_damped와 같은 꼴). PC 조사의 1e4 N·s/m는 기본값만 확인했다.
2. L < l*/√3에서 힘이 0으로 떨어지는 불연속은 사건으로 잡지 않는다. 그 길이에서는 짧은 끝 정지 장치가 함께 켜진다.
3. PC 조사 메모의 "최소 부피는 신장 끝 부피의 10%"는 확인하지 못해 넣지 않았다.

## 시험 모델

- U1: 닫힌 근육 (p0 0.5 MPa), 열 포트는 전도 10 W/K로 293.15 K에 잇는다. 질량 2 kg, 스프링 1e4 N/m, 감쇠 100 N·s/m, 힘 300 sin(2πt) N.
- U2: U1과 같은 꼴, p0 0.3 MPa, 질량 20 kg, 힘 1500 sin(2πt) N. 긴 끝 정지 장치 (L > 0.6108 m)에 닿는다.
- 기준해: 닫힌 근육은 기체 질량 M이 일정하므로 p = M Z R T/V(L), M c_v dT/dt = Q − p dV/dt. 상태 [T, x, v]를 DOPRI5 rtol 1e-12로 푼다.
