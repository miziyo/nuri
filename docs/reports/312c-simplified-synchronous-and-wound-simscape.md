# 312c 보고: Simplified Synchronous Machine, 계자 권선 동기기 Simscape 비교

- Simplified 기준해 대 Simscape: C1 3.7e-10, C2 3.5e-7. Nuri 대 기준해 (DOPRI5·BDF) 2.9e-9 이하. 단위 시험 8 통과.
- Round Rotor·Salient Pole 기준해 대 Simscape: A1 1.2e-8, A1s 9.2e-8, A2 8.9e-9, A2s 3.7e-7, B1 1.7e-8, B1s 1.7e-7,
  B2 7.7e-9, B2s 4.0e-7. 311y의 pu 기준 (계자 i_fd,b = L_adu I_fd0)과 식이 Simscape와 맞다.
- 겪은 문제: 3 s 무부하 기준해를 DOPRI5로 풀면 강성 (R_load ≈ 6e4 pu) 때문에 10분을 넘었다 → BDF로 바꿈.
