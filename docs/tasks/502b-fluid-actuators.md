# 502b 작동기 (TL, G, MA)

## 목표

Single-Acting Actuator, Double-Acting Actuator의 열액체 (TL), 기체 (G), 습공기 (MA) 판 6개를 만든다.

## 식

문서에 따르면 각 블록은 Foundation Translational Mechanical Converter (TL/G/MA), Translational Hard Stop,
Ideal Translational Motion Sensor를 묶은 것이다 (쿠션·마찰은 켤 때만). 502의 IL 작동기와 같은 틀 (`FluidActuator`)로
방 변환기와 Hard Stop으로 펼친다. 방 B는 방향 −s, 변환기 변위 x − s L_s (502 Simscape로 확인).
복동은 방마다 열 포트가 있다 (HA, HB). 단동은 H 하나.

## 추정

1. TL 변환기의 포트 A 면적은 피스톤 면적이다 (Nuri `TranslationalMechanicalConverterTL`이 그렇게 둔다).
2. G, MA의 포트 A (B) 면적 매개변수 이름 area_A (area_B), 시작 온도 T0 (T0_A, T0_B).
3. 포트 순서는 IL 작동기에서 옮겼다 (단동 LConn [C A], RConn [p R H]).

## 범위 밖

압축성 없는 TL, 쿠션, 마찰, 다물체 입력, 위치 출력 p, G-IL, TL-G, Air Muscle (G).

## 시험 모델

T1, T2 (TL), G1, G2 (G), M1, M2 (MA). 대기 저장조 → 질량 유량 원천 (일률 없음) → 방 A → 흐름 저항 → 대기,
(복동) 방 B → 흐름 저항 → 대기. 열 포트는 단열. 피스톤에 질량·스프링·감쇠기. 출력 v, x, p_A, T_A, (p_B, T_B).
기준해는 Foundation 부품을 직접 이은 같은 회로 (펼침만 확인). 식은 Simscape 기록으로 확인한다.
