# 502h 실린더 쿠션 (TL)

## 목표

Cylinder Cushion (TL)을 만든다.

## 식 (PC가 Simscape 정상 유량 기록으로 확인, 2026-12-23)

A–B 사이 병렬 저항 3개. C_d 0.64, Re_c 150, 압력 회복 없음, 포트 면적 = 피스톤 면적 A_p (piston_area, 기본 0.01 m²).

1. 쿠션 오리피스: Local Restriction (TL) 꼴 Δp = ½ρ̄(1 − r²) v √(v² + v_c²), v = ṁ/(C_d ρ̄ S), v_c = Re_c ν̄ √(π/(4S))/C_d.
2. 플런저 틈, 3. 체크 밸브: IL 꼴 ṁ = C_d S √(2ρ̄/(1 − r²)) Δp/(Δp² + Δp_c²)^(1/4), Δp_c = ρ̄/2 (Re_c ν̄/(C_d D_h))².
   면적 식은 Cylinder Cushion (IL)과 같다 (502g).

ρ̄, ν̄는 두 포트 풍상 온도의 물성 평균이다. 저항마다 Φ_A + Φ_B = 0 (저장, 열 손실 없음).
Simscape 포트 LConn [C A], RConn [R B]. Nuri 사용자 마디 (A, B, C, R).

## 구현

`add_component!`가 `LocalRestrictionTL` (고정) 하나와 새 부품 `CushionOrificeTL` 둘 (플런저 틈은 상태 x와 기계 포트 C, R을 가진다)로 펼친다.

## 추정

1. 체크 밸브의 에너지 식은 기록되지 않아 다른 두 저항과 같다고 둔다.

## 시험 모델

K3: 502b T1 (단동 작동기 (TL), 물 표)의 공급 쪽에 쿠션 (K1과 같은 쿠션 값, A_p = 1e-3 m²). s에도 흐름 저항이 있다.
기준해: 같은 회로 BDF rtol 1e-12. 식은 단위 시험에서 IL 오리피스 식과 따로 대조한다 (r → 0).
