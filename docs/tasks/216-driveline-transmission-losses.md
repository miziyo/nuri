# 216 Transmission (Gears) 손실

보호 `.sscp` 블록이고 문서에 식이 없다. PC MATLAB 탐침 (2026-12-22)으로 정했다.

## 탐침 결과 (B 1000 rpm, 출력 J 1 + 감쇠 0.1, 정상 상태)

- 손실 없음 1단: τ_B = 1.97958, τ_F = −4.55303 N·m (비 정확히 1).
- constant 0.95, B 구동: τ_B = |τ_F| / (r η) = 2.08377. F 구동 (외부 100 N·m): B가 받는 토크 = 주는 쪽 × η.
- constant는 후진에도 같은 η. gear 모델만 전진 기어별 효율과 후진 reverse_efficiency를 쓴다.
- pwr_thr (기본 1 mW)는 출력 일률 문턱. 매끈 함수는 tanh(4x)에 가깝지만 같지 않다 (x = 0.04에서 0.144 대 0.164).

## 식

일률 P = τ_c ω_B / r_k (τ_c는 클러치가 F에 주는 토크).

    P > 0: q_B = τ_c / (r_k η_s),  P < 0: q_B = τ_c η_s / r_k,  η_s = 1 − (1 − η) tanh(4 |P| / P_th)

점성 [b_B, b_F]는 각 축에 b ω를 더한다. 키워드: `friction_model` (:none, :constant, :gear), `efficiency`,
`gear_efficiencies`, `reverse_efficiency`, `power_threshold_W`, `viscous_N_m_s_rad`. CLI 키는 Simscape 이름
(friction_model, efficiency, efficiency_tlu, reverse_efficiency, pwr_thr, mu_visc).

## 시험

- 단위 `probe_fixes.jl` 216 절: 탐침 토크 값, 효율 선택, 계수의 미분.
- 벤치 C8 (`bench_couplings.jl`): 토크 20 sin(2π t) → J_B 0.1 — 1단, 효율 0.95, 점성 — J_F 1 + 감쇠 1.
  일률 방향이 여러 번 바뀐다. 기준해는 손으로 세운 식 (ω_B'를 이분법으로 풂). DOPRI5 9.0e-9, BDF 3.8e-9.

## 미룸

- 시간 전환 모델, 열 포트, pwr_thr 매끈 함수의 정확한 꼴.
