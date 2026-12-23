# 502g 실린더 쿠션 (IL, IL-PB)

## 목표

Cylinder Cushion (IL), (IL-PB)를 만든다. TL은 다음 묶음이다.

## 식 (PC가 Simscape 블록 안을 확인, 2026-12-23)

A–B 사이 병렬 저항 3개. 모두 C_d 0.64, Re_c 150, 포트 면적 ∞, 압력 회복 없음.

1. 쿠션 오리피스: 고정 면적 S_co.
2. 플런저 틈: S = S_leak + (S_pl − S_leak) λ_s, λ = (o x − L_pl)/(D/4), D = √(4 S_pl/π).
3. 체크 밸브 A → B: S = S_cv,leak + (S_cv,max − S_cv,leak) λ_s, λ = (p_A − p_B − p_crack)/(p_max − p_crack).

저항 하나: ṁ = C_d S √(2ρ̄) Δp/(Δp² + Δp_c²)^(1/4), Δp_c = ρ̄/2 (Re_c ν/(C_d D_h))², D_h = √(4S/π).
λ_s는 Simscape 밸브의 조각 다항식이다 (w = f/2): λ²/(2w(1 − w)), (λ − w/2)/(1 − w), 1 − (1 − λ)²/(2w(1 − w)).
플런저 위치 x = x_R − x_C는 x0에서 적분한다. 쿠션은 힘을 내지 않는다. o는 방향 (+1, −1).
Simscape 포트 LConn [C A], RConn [R B]. Nuri 포트 순서 (A, B, C, R).
IL-PB (PC 확인): 같은 식, A, B 자리에 Af, Bf, 플런저 위치 x = x_F − x_B (블록 길이, 피스톤 쪽 배치와 상관없음), x0와 방향 없음.
Nuri 포트 순서 (Af, Bf, B, F). Simscape 포트는 피스톤 F 쪽 LConn [B Af Bf], RConn [F], B 쪽 LConn [B Bf Af].

## 추정

1. 플런저 틈의 λ_s도 같은 매끈 계수를 쓴다.
2. 압력 단위 매개변수 p_crack_differential, press_max_differential은 Δp다 (절대압이 아니다).

## 시험 모델

K1: 502 L1의 공급 쪽에 쿠션 (A = 공급 마디 s, B = 방 a). s에도 층류 누설이 있어 유량이 줄면 방이 쿠션을 거꾸로 지나 빠진다.
플런저 길이 0.05 m, 쿠션 오리피스 1e-5 m² (나머지는 Simscape 기본값). 피스톤은 x = 0.02에서 행정 끝 0.1까지 간다.
독립 기준해: 상태 [p_A, x, v]의 식을 따로 쓰고 공급 마디 압력은 이분법으로 푼다 (DOPRI5 rtol 1e-12).
K2: K1을 위치 기반 부품 (502f 작동기, 쿠션 (IL-PB), PB 질량·스프링·감쇠기)으로 옮긴다. 막대 0.1 m, 플런저 길이 0.15 m (= 0.05 + 막대).
기준해는 K1 기준해의 변위에 막대 길이를 더한 것이다.
