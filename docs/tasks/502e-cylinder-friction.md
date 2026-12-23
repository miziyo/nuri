# 502e 실린더 마찰 (IL, TL, IL-PB)

## 목표

Cylinder Friction (IL), Cylinder Friction (TL), Cylinder Friction (IL-PB)를 만든다.

## 식 (문서)

v = v_R − v_C (IL-PB는 v_F − v_B). F_c = F_pre + f_c (p_A,g + p_B,g), 게이지 압력은 환경 압력 기준.
F_Coulomb = F_c tanh(v/v_C), v_C = v_brk/10. F_Stribeck = √(2e) (R − 1) F_c (v/v_s) exp(−(v/v_s)²), v_s = √2 v_brk.
F_viscous = f_v v. 합은 Foundation Translational Friction처럼 세 항의 합이다 (추정 1).
기본값: R 1.2, v_brk 0.1 m/s, F_pre 20 N, f_c 1e-6 N/Pa, f_v 100 N·s/m, 환경 압력 대기압.

## 추정

1. 마찰력은 세 항의 합이고 R에서 C로 (IL-PB는 F의 움직임을 막는 쪽으로) 흐른다.
2. 환경 압력 :atmospheric은 각 포트 유체 (IL 물성, TL 설정)의 대기압이다.
3. 게이지 압력은 포트마다 0에서 자른다 (Simscape 원본으로 확인).

## 범위 밖

Same fluid on both sides는 Nuri에서 따로 두지 않는다 (A, B가 서로 다른 회로망이어도 된다).

## 시험 모델

F1: 502 L2에 Cylinder Friction (IL) (R 1.5, v_brk 0.01 m/s, F_pre 20 N, f_c 1e-4 N/Pa, f_v 100 N·s/m). 독립 기준해는
502 L2 식에 마찰을 더해 DOPRI5 rtol 1e-12. F2: 502b T2에 Cylinder Friction (TL), 기준해는 같은 회로 BDF rtol 1e-12.
IL-PB는 단위 시험에서 미끄러지는 질량으로 IL과 같은지 본다.
