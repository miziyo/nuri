# 312d: Fully Differential Op-Amp

## 범위
- `FullyDifferentialOpAmp` (`src/lib_electrical/fully_differential_op_amp.jl`, 합성): 입력 R·C 망, cm 단자 R_ocm,
  출력 단 `EEFullyDifferentialStage` (상태 s₊, s₋, 모드 = 출력마다 위·아래 멈춤). 기본값은 MathWorks 문서 값.

## 식 (PC 측정, docs/problems/311y-pc-probe.md 6절, 문서에는 식 없음)
- ds±/dt = clamp(2π f (±A v_in/2 − s±), ±V̇/2), 출력 ± = v_cm + s± 뒤 직렬 R_out.
- 출력마다 접지 기준 V_max 이상에서 커지려 하면, V_min 이하에서 작아지려 하면 s를 멈춘다. cm은 제한하지 않는다.
- 입력: 각 입력 – R_diff/2 – 중간점 – (R_com − R_diff/2) – 접지, 용량은 2 C_diff, 1/(1/C_com − 1/(2 C_diff)).
- cm 단자: R_ocm – (V₊ₛ + V₋ₛ)/2.

## 모드 처리
- 감시 함수 출력마다 3개 (경계 2개 + 부호 붙인 변화율). 변화율 감시는 풀린 출력이 경계 안이면 상수 1 (대칭 회로의
  반올림 잡음 사건 방지). 경계를 넘을 때 감시 값이 뛰므로, 멈춤을 푸는 것은 변화율이 실제로 0 근처나 반대쪽일 때만.
- 두 출력이 같은 시각에 경계에 닿는 사례 (G2, G6)에서 모드 정리가 오가지 않게 멈춘 출력은 변화율 쪽이 같으면 유지.

## 미룸
- G1b, G1d, G2b, G2c, G4: NuriODE BDF 시작 걸음 문제 (공통, 다른 스레드가 고치는 중).
  `benchmarks/lib_electrical/fully_differential_op_amp_pending.jl`로 확인한다.
- 제한에 닿은 채로 cm이 움직이는 거동 (Simscape도 G3b 실패).
