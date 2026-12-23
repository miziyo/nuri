# 502f 위치 기반 작동기 (IL-PB)

## 목표

Single-Acting Actuator (IL-PB), Double-Acting Actuator (IL-PB)를 만든다.

## 구조 (PC가 Simscape simlog로 확인, 2026-12-23)

블록 안은 기존 Foundation 부품을 잇는다.

- casing Spacer (PB): 길이 = 행정 L_s.
- rod Spacer (PB): 길이 = 막대 길이 L_rod.
- 방: Translational Mechanical Converter (IL-PB). 단동 1개, 복동 2개. 부피 = 사체적 + 면적 × 방 길이.
- Hard Stop (PB) 2개: 수축 쪽 간격 x, 신장 쪽 간격 L_s − x. 모델은 smooth, full_undamped, full_damped만.

블록 길이 L = x_F − x_B = x + L_rod, 피스톤 변위 0 ≤ x ≤ L_s.
피스톤이 F 쪽 (기본): casing은 B ~ B + L_s, rod는 피스톤 ~ F. 방 Af는 B와 피스톤 사이 (길이 x),
방 Bf는 피스톤과 casing 끝 사이 (L_s − x). 피스톤이 B 쪽이면 casing은 F − L_s ~ F, rod는 B ~ 피스톤이다.
단동 방향 Extension은 방이 Af 자리, Retraction은 Bf 자리다.
Simscape 포트: 단동 LConn [B Af], RConn [F], 복동 LConn [B Af Bf], RConn [F]. Nuri 포트 순서는 (Af, (Bf), B, F)다.

## 추정

1. 단동 "피스톤이 B 쪽" 배치는 복동처럼 뒤집었다고 둔다 (PC에서 확인하지 못했다).
2. Simscape 매개변수 이름은 IL 작동기와 같다고 두었다 (MATLAB 스크립트에서 확인).

## 범위 밖

Hard Stop 모델 :impact (Simscape 블록에도 없다).

## 시험 모델

P1, P2: 502 L1, L2와 같은 회로를 위치 기반 부품으로 잇는다. B는 바닥, F에 Mass (PB) 5 kg,
B–F에 Translational Spring (PB) (2e3 N/m, 쉬는 길이 0.1 m = L_rod, 시작 길이 0.12 m)와 Damper (PB) 200 N·s/m.
식이 502 L1, L2와 같으므로 독립 기준해는 502 기준해 (DOPRI5 rtol 1e-12)의 x에 L_rod를 더한 것이다.
