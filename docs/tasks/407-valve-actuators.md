# 407 — 밸브 작동기와 힘 (1차분 8개)

## 범위

- Spool Orifice Flow Force (IL), Proportional Valve Actuator (Fluids), Pilot Valve Actuator (IL), Cartridge Valve Actuator (IL).
- Hydraulic Single-Acting, Double-Acting, Cartridge, 4-Port Cartridge Valve Actuator (H).
- 나머지 9개 (2-Position, 3-Position, Valve Actuator, Proportional and Servo-Valve Actuator, Double-Acting Servo Cylinder,
  Valve Hydraulic Force, Spool Orifice Hydraulic Force, Double-Acting Servo Valve Actuator (IL), Multiposition Valve Actuator)는
  문서 식이 없거나 (H 문서는 열리지 않음) 단계 운동 규칙이 복잡해 .ssc를 본 뒤 한다.

## 식의 출처 (Simscape Fluids 문서)

- 유동력: F = −ṁ²/(ρ S) cos α ε, α = 0.3663 + 0.8373 (1 − exp(−h/(1.848 c))). 부품은 흐름 센서처럼 p_A = p_B를 둔다.
- 비례 작동기: I_G = clamp(K A, ±x_stroke), dd/dt = (I_G − d)/τ.
- 파일럿 작동기: F = (p_X − p_atm) A_X (− (p_Y − p_atm) A_Y), x = ε s λ_s((F − F_pre)/(K s)).
- 카트리지 작동기: F = p_A A_A + p_B A_B − p_X A_X (− p_Y A_Y), A_X = A_A/비, A_B = A_X − A_A (+ A_Y).
- 작동기 동역학 (선택): dx/dt = (x_steady − x)/τ.

## 가정 (확인 대기)

- 복동 파일럿 작동기의 위치: x = ε (s_X λ_s(F̂_X) − s_Y λ_s(F̂_Y)), F̂_Y = (−F − F_pre,Y)/(K_Y s_Y).
- H 작동기 4개는 IL 식 (계기압)을 썼다.
- 유동력의 둥근 구멍 면적은 Spool Orifice (IL)의 활꼴 식 (θ − sin θ)이다. 문서 표기 sin(θ/2)는 오기로 본다.

## 시험

- 식별 값 비교 (손으로 쓴 식, 1e-12), 행정 제한, 방향, 동역학 미분.
- 망: 비례 작동기와 파일럿 작동기의 1차 지연 해석해 d(t) = d_∞ (1 − exp(−t/τ))와 비교 (1e-9).
