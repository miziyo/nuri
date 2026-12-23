# 311y: 계자 권선 동기 기계 (Synchronous Machine Round Rotor, Salient Pole, Model 1.0)

## 범위
- `SynchronousMachineRoundRotor` (q축 제동 권선 2), `SynchronousMachineSalientPole` (q축 제동 권선 1): 기본 (fundamental)
  pu 매개변수, 영상 포함·제외, 처음 자속 지정. 공통 부품 `EEWoundSynchronousMachine`.
- `SynchronousMachineModel1`: SI dq0 식, 계자 권선, 제동 권선 없음, 관성·감쇠, (L_d, L_q, L_0) 또는 (L_s, L_m, M_s).
- 파일: `src/lib_electrical/synchronous_machines_wound.jl`, `case_registry_311y.jl`.

## 식 (문서, 회전자 좌표 pu, 발전기 규약)
- 기준값: V_b = √(2/3) V_LL, I_b = √2 S/(√3 V_LL), ω_b = 2π f, T_b = S N/ω_b. 계자 (상호 pu, L_adu 기준):
  i_fd,b = L_adu I_fd0, e_fd,b = S/i_fd,b (I_fd0 = 무부하 정격 전압을 내는 계자 전류). 문서 기본값으로
  R_fd e_fd,b/i_fd,b · I_fd0 = 92.95 V가 블록 "Field circuit voltage" 기본값과 같다 (Salient Pole 숨은 기본값 216.54 V는
  이 식으로 222 V라 PC 확인 대기).
- dψ_d/dt = ω_b (e_d + ω_r ψ_q + R_a i_d), dψ_q/dt = ω_b (e_q − ω_r ψ_d + R_a i_q), dψ_0/dt = ω_b (e_0 + R_a i_0),
  dψ_fd/dt = ω_b (e_fd − R_fd i_fd), 제동 dψ/dt = −ω_b R i.
- ψ_d = −(L_ad + L_l) i_d + L_ad i_fd + L_ad i_1d, ψ_fd = L_ffd i_fd + L_ad i_1d − L_ad i_d, ψ_1d = L_ad i_fd + L_11d i_1d − L_ad i_d,
  q축 같은 꼴 (L_aq), ψ_0 = −L_0 i_0. T_e = ψ_d i_q − ψ_q i_d.
- Model 1.0: 문서 SI 식 (docstring).

## 기준해·비교
- G1·G2·P1·P2: 정격 1e4 VA, 400 V, 50 Hz, N 2, 일정 속도, 계자 직류 전압, 무부하 또는 Y 10 Ω. 기준해는 dq pu 식
  (부하 e_dq = R i_dq).
- S1·S2: Model 1.0 기본값, 자유 회전자, Y 저항 부하. 기준해는 abc 인덕턴스 행렬 식 (블록과 다른 좌표).
- Simscape 비교는 PC 측정 (lib_electrical_311y_probe.m) 대기.

## 미룸
- 표준 매개변수 (X, T → 기본 매개변수 변환), 포화, 부하 조류 시작, 열 포트, pu 측정 출력. Model 1.0 표 선택지, 델타·개방 끝 권선.
- Model 1.0은 이상 각속도 원천과 함께 쓸 수 없다 (관성 상태가 입력에 묶임: 공통 코드가 입력 미분을 모름).
