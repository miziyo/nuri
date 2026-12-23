# 312h 보고: 기계·선로·필터·래치 Simscape 맞추기

- 고친 뒤 Simscape 대비 최대 상대 오차 (DOPRI5/BDF 중 큰 값, 한계 1e-5 그대로):
  - Average-Value Inverter I2 3.0e-15.
  - Transmission Line (Three-Phase) P1 4.1e-7, S1 (C1 0.013 µF/km) 3.3e-7.
  - PMSM (Single-Phase) S1 2.3e-9 (다른 PMSM 사례 2.7e-9 이하 그대로).
  - Model 2.1 T1·T2, GENTPJ J1 1.2e-10 이하, GENTPJ J2 1.0e-6 (벤치가 이제 기록을 읽는다).
  - Induction Machine (Single-Phase) U1~U3 1.8e-9 이하 (벤치가 이제 기록을 읽는다).
  - Delta-Connected Load (306b T2) 7.0e-10 (176).
  - D Latch S3 9.1e-7 (t = 0 한 점 제외, 이유는 작업 문서).
- 기준해 대비: 3상 선로 DOPRI5 1.2e-9, BDF 3.1e-8 이하. 고조파 필터 DOPRI5 2.2e-7, BDF 4.7e-9 이하.
- 남은 차이 (CSV를 넣지 않음, 한계를 넓히지 않음):
  - Passive Harmonic Filter S1 1.6e-4, D1 2.5e-4, H1 2.2e-4, N1 3.2e-4: 기생 R_C·G_L이 기록 맞춤 추정이다.
  - S-R Latch S4 0.98: 잡히는 순간의 규칙을 모른다 (작업 문서).
  - D Flip-Flop S1·S2 0.98: 클록 전환점 규칙 미확정.
- 겪은 문제:
  - 3상 선로 마디 부품의 바깥 생성자가 기본 생성자와 인자 수가 같아 덮어써졌다 → `ee_transmission_line_shunt` 함수로 바꿈.
  - 이상 !Q의 clamp가 있는데 `is_linear`가 기본 true라 회로망이 야코비안을 한 번만 풀어 !Q가 1e-3 틀렸다.
  - 단상 유도기 전환은 상승 감시 함수만 쓴다. 모드 정리는 양수 상승 감시 함수를 바로 전환하므로 "0 지남"은 넘은 순간의
    부호를 모드 (2, 3)에 담아 한쪽 방향으로만 감시한다.
