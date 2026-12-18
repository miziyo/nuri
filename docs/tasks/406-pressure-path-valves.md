# 406 — 경로가 여러 개인 압력 밸브 12개 (파일럿 체크, 카운터밸런스, 3방향 감압, 셔틀)

## 범위

- IL: Pilot-Operated Check, Counterbalance, Pressure-Reducing 3-Way, Shuttle Valve.
- H: Pilot-Operated Check, Counterbalance, Pressure Reducing 3-Way, Shuttle Valve.
- G·TL·MA: Pilot-Operated Check. TL: Counterbalance.

## 식의 출처 (Simscape Fluids IL 블록 문서)

- 파일럿 체크 (A, B, X): 열림 p_c = k_p p_pilot + (p_A − p_B), 닫힘 p_c = −k_p p_pilot + (p_A − p_B).
  p_pilot = p_X − p_A (열림) 또는 p_X − p_B (닫힘), 계기압이면 p_X − p_atm. 면적은 체크 밸브와 같다.
- 카운터밸런스 (L, B, P): 릴리프 L→B p_c = R_p p_P + p_L − R_b p_B. 체크 B→L은 체크 밸브와 같다.
- 3방향 감압 (P, A, T): p_c = p_A − p_T. P→A 상시 열림 (p_set, Δp_reg), A→T 상시 닫힘 (p_set + Δp_reg + Δp_tran, Δp_reg).
- 셔틀 (A, A1, B): S_AB = S_max (1 + 2(1 − f)(p̂ − 1)), S_A1B = S_max (1 − 2(1 − f) p̂). 두 식을 선형 규칙으로 바꿔 쓴다.

## 확인 대기

- 파일럿 비 기본값 (5로 둠), 카운터밸런스 체크 경로의 제어 압력 (p_B − p_L로 둠), 셔틀 매끈하게 하기 (문서는 면적을, 여기서는 열림 비를 매끈하게 한다).
- H 블록 기본값과 식 (IL 식을 씀). 표 매개변수화는 없다.

## 시험

- 제어 압력 식, 경로 면적과 유량, 야코비안 (제어 압력 열), 열림 동역학, 분야별 위임, 매개변수 검사.
- 벤치마크 C1 (IL 3방향 감압 + 펌프), C2 (H 셔틀 + 카운터밸런스): 손으로 쓴 상태 방정식 기준해.
