# 502 작동기 (IL)

## 목표

Simscape Fluids의 Single-Acting Actuator (IL), Double-Acting Actuator (IL), Single-Acting Rotary Actuator (IL),
Double-Acting Rotary Actuator (IL)을 만든다.

## 식

문서에 따르면 작동기는 Foundation 기계 변환기 (IL), Hard Stop, 운동 센서를 묶은 블록이다.
Nuri `ActuatorIL`은 회로망에 더할 때 방 변환기 (`MechanicalConverterIL`)와 Hard Stop으로 펼친다.

- 변위 x = x_R − x_C, 방향 s. 방 A: V_A = V_dA + S_A s x (x = 0이면 방 A가 사체적).
- 방 B (복동): V_B = V_dB + S_B (L_s − s x). 변환기 방향 −s, 변환기 변위 x − s L_s.
- 방마다 (dρ/dp) V ṗ + ρ V̇ = ṁ, R에서 C로 흐르는 힘은 S s_k (p_env − p_k).
- 행정 끝: s = +1이면 [0, L_s], s = −1이면 [−L_s, 0]. 기본은 매끈한 전이 (감쇠 반발) Hard Stop이다.
- 회전은 S 대신 체적 변위 D [m³/rad], 변위 대신 각도다.

## 추정 (Simscape 대조로 확인)

1. 복동 방 B의 부피 꼴 V_dB + S_B (L_s − s x) (문서에 식이 없음).
2. 기본 Hard Stop 방식 (매끈한 전이, 감쇠 반발)이 Foundation Translational/Rotational Hard Stop의 같은 방식과 같다.
3. 회전 복동의 기본값 (D_A = D_B = 1e-4 m³/rad, 행정 5 rad)은 단동 회전에서 옮겼다.

## 범위 밖

쿠션 (Cylinder Cushion), 마찰 (Cylinder Friction), 다물체 입력 (위치 입력), 위치 출력 p (운동 센서로 대신 잰다),
G-IL, IL-PB, Rotating 작동기.

## 시험 모델

L1 (단동), L2 (복동), R1 (단동 회전), R2 (복동 회전). 대기 저장조 → 질량 유량 원천 0.15 sin(2πt) + 0.15 kg/s → 방 A,
방마다 층류 누설로 대기에 돌아간다. 피스톤에 질량, 스프링, 감쇠기. 피스톤이 위 행정 끝에 닿았다가 돌아온다.
출력 v, x, p_A, (p_B). 기준해는 상태 [p_A, (p_B), x, v]의 ODE (DOPRI5 rtol 1e-12).
