# 312a: 과도·차과도 리액턴스 동기 기계 (Synchronous Machine Model 2.1, GENTPJ)

## 범위
- `SynchronousMachineModel21`: 포트 (a, b, c, fd+, fd−, R, C), 기본·표준 매개변수화 (개방 시간 상수), 계자 = 저항.
- `SynchronousMachineGENTPJ`: 포트 (a, b, c, R, C), 입력 E_fd (pu), 포화 None.
- 공통 부품 `EESubtransientMachine` (`src/lib_electrical/synchronous_machines_subtransient.jl`).

## 식 (문서)
- 고정자 대수식 (회전자 좌표 pu, 발전기 규약): e_d = s e''_d − R_a i_d + X''_q i_q, e_q = s e''_q − X''_d i_d − R_a i_q
  (Model 2.1 s = 1, GENTPJ s = ω_r). 상 전류는 단자 전압에 바로 달려 야코비안을 `LocalDual`로 구한다.
- 토크 T_e = e''_d i_d + e''_q i_q − (X''_d − X''_q) i_d i_q.
- 상태 식은 docstring. 기본 → 표준 매개변수는 고전 근사식 (Kundur): Round Rotor 문서 기본값에서 문서 표준 기본값
  (X'_d 0.3, X''_d 0.23, T'_d0 8 s, T''_d0 0.03 s)이 나오고, Model 2.1 L_1q·R_1q에서 X''_q 0.25, T''_q0 0.07 s가 나와
  Simscape도 이 식을 쓴다고 본다 (PC 확인 대기).
- Model 2.1 계자: e_fd = R_fd i_fd (상호 pu), E_fd = i_fd/I_fd0 (비상호 pu, 가정). R_fd,SI = R_fd S/(L_adu I_fd0)².

## 기준해
- T1·T2 (Model 2.1), J1·J2 (GENTPJ): 1e4 VA, 400 V, 50 Hz, N 2, 일정 속도, Y 10 Ω 또는 무부하, E_fd = 1.
  기준해는 부하를 넣은 dq 고정자 식을 따로 풀었다. Nuri 대 기준해 4.0e-10 이하.

## 미룸
- 단락 시간 상수 입력, GENTPJ 포화 (S10, S12, 표, K_is), 열 포트, pu 측정 출력, 부하 조류 시작.
- Simscape 비교 (PC 측정 요청 예정).
