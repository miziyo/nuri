# 311y 보고: 계자 권선 동기 기계

- Round Rotor·Salient Pole (G1, G2, P1, P2): Nuri BDF 대 기준해 1.8e-7 이하 (무부하 μA 전류 행), 부하 사례 2.2e-10.
- Model 1.0 (S1, S2): Nuri DOPRI5·BDF 대 abc 기준해 7.4e-9 이하.
- 단위 시험 20 통과 (기준값, 무부하 정상 전압 = V_b, 입력 검사, 등록, 기준해).
- 이름 충돌 주의: `EESynchronousMachine`은 이미 PMSM 공통 부품 이름이다. Julia 1.12+는 구조체 재정의를 허용해 오류
  없이 덮어쓴다 → 새 부품은 `EEWoundSynchronousMachine`.
- Simscape 비교는 PC 측정 대기 (요청 범위: Round Rotor, Salient Pole, Simplified SM, Thyristor, LDMOS, IGBT, 차동 Op-Amp).
