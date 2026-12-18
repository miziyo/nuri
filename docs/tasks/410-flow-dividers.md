# 410 — Flow Divider, Flow Divider-Combiner (H), Thermostatic Expansion Valve (2P)

## 범위

- Flow Divider (H), Flow Divider-Combiner (H). 이 PR.
- Thermostatic Expansion Valve (2P). 저장소의 2상 물성표가 물뿐이라 Simscape 기준값을 물로 다시 재서 맞춘다.

## 식의 출처

- 두 블록 모두 보호 파일이라 원문 식이 없고 문서 페이지도 열리지 않았다. PC의 Simscape R2026a에서 내부 절점 값
  (simlog)으로 연결을 확인하고, 정상 상태 힘 평형으로 피스톤 방향과 용수철 부호를 정했다.
- Flow Divider: P → 고정 오리피스 → A₁ → 둥근 구멍 오리피스 (h_A = h_A0 + x) → A, B쪽은 h_B = h_B0 − x.
  서보 실린더 (관성 없음)가 p_A₁ − p_B₁을 받는다.
- Flow Divider-Combiner: 같은 오리피스 배치에 피스톤 두 개 (A₁–P, B₁–P), 용수철 세 개, 피스톤 사이 간격 정지.

## 시험

- 유량원 → 밸브 → 고정 오리피스 두 개 (1e-5, 2e-5 m²) 회로에서 Simscape 값과 대조 (위치, q_A, p_P).
- 야코비안 차분 비교, 매개변수 검사.

## 온도식 팽창 밸브 (2P)

- 식: Simscape 문서 식. p_bulb = p_sat(T_bulb), S_eff = β((p_bulb − p_B) − Δp_s), ṁ = S_eff √(2/v_in) Δp/(Δp² + Δp_lam²)^¼.
- 문서에 없는 것 (Simscape 수치로 정함): 최대 면적은 Q_max/Δh_max로 정한다. Δh_max의 과열도는
  ΔT_max = ΔT_s + (ΔT_n − ΔT_s) Q_max/Q_nom이다 (완전 열림 ṁ가 4e-6 안에서 맞음).
- 하지 않은 것 (옵션 목록): MOP 제한, 외부 균형 포트 E, 표 매개변수화, 매끄럽게 하기 (smoothing factor).
