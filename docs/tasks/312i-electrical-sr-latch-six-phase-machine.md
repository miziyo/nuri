# 312i: S-R Latch 되먹임 모델, Synchronous Machine (Six-Phase)

## 1. S-R Latch 되먹임 (docs/problems/178, PC 측정 docs/problems/312i-pc-latch-probe.md 3절)

- `SRLatch(; output_feedback=true)` (Simscape, 기본): 출력 전압이 입력으로 되돌아간다.
  - f(v) = clamp((v − V_IL)/(V_IH − V_IL), 0, 1).
  - v_S > V_IL이고 v_R > V_IL이면 u = 0. 아니면 u = (1 − f(v_R))·min(1, f(v_S) + f(v_Q)).
  - 출력 저항 앞 원천 전압 = V_OL + (V_OH − V_OL) u. 그 뒤 출력 단 (R_out, C_out)은 다른 순차 블록과 같다.
- 모드 비트 1 = S > V_IL, 2 = R > V_IL. 감시 함수는 방향 0 (v − V_IL)이다. `settled_mode`는 늘 전압으로 비트를 다시 정한다.
- clamp 꺾임이 있으므로 `is_linear(::SRLatch) = !output_feedback`이다.
- `output_feedback=false`: 예전 이산 모델 (확정 입력 값 + 모드의 Q).
- 기준해 (sequential_logic_fixtures.jl `latch_feedback_reference`): 사인 입력이 V_IL·V_IH를 지나는 시각으로 구간을 나누고 DOPRI5
  rtol 1e-12로 출력 단 1차식을 푼다.

## 2. Synchronous Machine (Six-Phase) (synchronous_machine_six_phase.jl)

- 3상 묶음 둘 (ABC, XYZ)과 계자, 감쇠 권선 kd, kq. 전동기 방향, 상태는 pu 자속 ψd1, ψq1, ψd2, ψq2, ψfd, ψkd, ψkq, (ψ01, ψ02), θ_r.
- 기준값 (PC 측정): 기준 전력은 묶음마다 S/2. V_b = √(2/3) V_LL, I_b = √2 (S/2)/(√3 V_LL), T_b = (S/2) N/ω_b.
  계자 포트의 기준은 고정자와 같다 (계자 값은 고정자로 환산한 값 그대로).
- 자속 식: ψ_dk = L_l i_dk + L_md (i_d1 + i_d2 + i_fd + i_kd), ψ_qk = L_l i_qk + L_mq (i_q1 + i_q2 + i_kq).
  두 묶음 사이 누설 상호 인덕턴스는 없다.
- XYZ는 ABC보다 30° 뒤진다 (Park 각 θ_e − π/6). `rotor_angle=:q_axis`면 θ_e − π/2.
- `zero_sequence=:include`면 중성점 포트 n1, n2와 영상 자속 상태가 있다. 영상 식은 평형 부하라서 Simscape로 확인하지 못했다.
- 벤치 (bench_synchronous_machine_six_phase.jl): S1 (영상 포함, d축, 계자 1 V, 부하 1 Ω·2 Ω),
  S2 (영상 뺌, q축, 계자 2 V, ABC 1 Ω + 1 mH, XYZ 3 Ω). 0.5 s, 5000 걸음, BDF만 (DOPRI5는 강성 때문에 너무 느림).
  S2의 1 mH에 Simscape는 병렬 1e-6 S를 둔다 (ωLG = 4e-7). Nuri 시험 모델은 이 컨덕턴스를 두지 않는다.

## 3. 미룬 것

- D Flip-Flop Simscape 규칙 (PC 측정 2절): 활성 에지에서 클록 기준만 바꾸고, 유지 시간 뒤 저장 값 f(D) (0~1),
  Q 지연 τ = (t_pd − t_hold)/R_out. 기준 전압 C₀, D₀를 붙잡는 상태와 유지 시간 시각 사건이 필요하다.
  정확도 점검 스레드는 D Flip-Flop을 "차이 인정"으로 두었다. Simscape 방식을 기본으로 할지 선택지로 둘지는 다음 묶음에서
  정한다 (프로젝트 규칙은 Simscape 기본). 기록 40개는 benchmarks/data/simscape_lib_electrical_312i_probe_dff_*.csv.
