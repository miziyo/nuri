# 502d 회전 단동 작동기 (IL)

## 목표

Rotating Channel (IL), Rotating Cylinder Force (IL), Rotating Single-Acting Actuator (IL)을 만든다.

## 식 (문서)

- Rotating Channel (IL): 포트 A (축), B (반지름 r_B), 입력 W [rad/s]. 압력 상승 P = ρ_A W² r_B²/2.
  안에 Orifice (IL)이 있다 (국부 저항).
- Rotating Cylinder Force (IL): 포트 X (밀도만 읽음, 유량 없음), C, R, 입력 W.
  F = ρ π W²/4 (r_o⁴ − r_i⁴ − 2 r_p² (r_o² − r_i²)), ρ는 X의 밀도.
- Rotating Single-Acting Actuator (IL): Rotating Channel (IL) (축 → 방, r_B = r_p) + Single-Acting Actuator (IL)
  + Rotating Cylinder Force (IL). 기본값 r_o 0.1, r_i 0.05, r_p 0.06 m, 관 면적 1e-3 m², C_d 0.64, Re_c 150.

## 추정

1. 회전 관의 저항은 p_A + P와 p_B 사이에 있다 (포트 면적 ∞, 압력 회복 없음, 고정 면적 = 관 면적). Simscape 원본으로 확인.
2. 원심 힘은 압력과 같은 방향이다 (방향 s로 R을 C에 대해 민다).
3. 작동기 피스톤 면적은 π (r_o² − r_i²)다.
4. 문서 힘 식을 그대로 쓴다 (고리 면 적분의 2배). Simscape 원본이 문서 식과 같다.

## 범위 밖

다물체 입력 p, 위치 출력 p, 쿠션, 마찰.

## 시험 모델

W1 (회전 단동 작동기)과 W2 (같은 회로를 세 블록으로 이음). 대기 → 유량 원천 (0.03 sin(2πt) + 0.03 kg/s) → 축 a →
회전 관 → 방 c, 층류 누설은 W1에서 a → 대기 (Simscape 작동기의 방에는 밖에서 이을 수 없다), W2에서 c → 대기. W(t) = 100 sin(2πt) + 300 rad/s. 출력 v, x, p_a, p_c.
독립 기준해는 상태 [p_c, x, v]의 식 (a는 이분법)을 DOPRI5 rtol 1e-12로 푼다.
