# 312c: Simplified Synchronous Machine, Round Rotor·Salient Pole Simscape 비교

## 범위
- `SimplifiedSynchronousMachine` (`src/lib_electrical/synchronous_machines_wound.jl`): 전압원 E (입력, 상 최댓값) 뒤 R, L.
  포트 a, b, c, n, R, C. SI 또는 pu (Z_b = V_LL²/S, L = X Z_b/ω_b, pu E에는 √(2/3) V_LL을 곱함).
- 311y Round Rotor·Salient Pole 기준해를 PC Simscape 기록 8건 (A1, A1s, A2, A2s, B1, B1s, B2, B2s)에 비교.

## 식 (PC 측정, docs/problems/311y-pc-probe.md)
- e_k = E sin(N θ_r − 2π(k−1)/3), L di_k/dt = e_k − (v_k − v_n) − R i_k (상 전류는 기계에서 나감).
- R 포트로 들어가는 토크 = Σ e_k i_k/ω (발전할 때 양). ω = 0이면 0으로 둔다 (가정).
- "s" 사례 시작 자속: ψ_d = ψ_1d = 1, ψ_fd = (L_ad + L_fd)/L_ad (pu).

## 기준해
- Simplified: 상마다 닫힌 해 (정상 사인 + 감쇠 항). C1 무부하 (1e6 Ω), C2 Y 저항 10 Ω, 0.1 s.
- 계자 권선 기계: 311y pu 식. 긴 무부하 기록 (3 s)은 고정자 시간 상수가 μs라 BDF rtol 1e-11로 푼다.

## 미룸
- Simplified Synchronous Machine Measurement (pu 측정 출력 블록), 열 포트, 부하 조류 시작.
