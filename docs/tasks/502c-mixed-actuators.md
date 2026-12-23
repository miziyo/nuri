# 502c 혼합 복동 작동기 (G-IL, TL-G)

## 목표

Double-Acting Actuator (G-IL), Double-Acting Actuator (TL-G)를 만든다.

## 식

문서에 따르면 G-IL은 Translational Mechanical Converter (IL) (방 A)과 (G) (방 B), Translational Hard Stop,
Ideal Translational Motion Sensor를 묶은 것이다. TL-G는 (TL) (방 A)과 (G) (방 B)를 묶는다.
502b의 `FluidActuator`로 펼친다. 방마다 매질이 다르므로 방 튜플의 형을 따로 둔다.

포트: G-IL (A 액체, B 기체, R, C, H 기체 방 열 포트), TL-G (A, B, R, C, HA, HB).
문서 기본값: G-IL 행정 0.1 m, 피스톤 면적 0.01 m², 사체적 1e-5 m³, 멈춤 강성 1e10 N/m.
TL-G 행정 0.1 m, S_A 0.01 m², S_B 0.01 m² (R2026a 대화 상자, 문서는 0.2 m, 1e-3 m²), 사체적 1e-4 m³, 멈춤 강성 1e6 N/m. 감쇠 150 N·s/m, 전이 1e-4 m.

## 추정

1. Simscape 포트 순서. G-IL은 LConn [H C A], RConn [p R B], TL-G는 TL 복동과 같은 LConn [HA C A], RConn [p HB R B].

## 범위 밖

압축성 없는 TL, 쿠션, 마찰, 위치 출력 p.

## 시험 모델

X1 (G-IL): 방 A 등온 액체 (502와 같은 물성·층류 누설, 유입 0.05 sin(2πt) + 0.05 kg/s), 방 B 기체 (저장조 n1,
흐름 저항). X2 (TL-G): 방 A 열액체 (T2와 같다), 방 B 기체. 피스톤·하중·멈춤은 502b와 같다.
출력 X1 v, x, p_A, p_B, T_B. X2 v, x, p_A, T_A, p_B, T_B. 기준해는 Foundation 부품 직접 연결 (펼침 확인).
