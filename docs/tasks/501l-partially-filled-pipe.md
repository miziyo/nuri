# 501l Partially Filled Pipe (IL)

## 목표

Simscape Fluids Partially Filled Pipe (IL)을 `PartiallyFilledPipeIL`로 만든다. 원본은 보호된 파일이라
식은 PC Simscape 탐침 12개에서 찾았다 (docs/reports/501l-partially-filled-pipe-probe.md).

## 식

포트 (A, B), A가 높이 차 H만큼 위. 입력 AL (A 바깥 액위), 출력 수위 l. 상태 l, 내부 미지수 ṁ_B.

- 운동량: p_A − p_B + ρ₀ g l = f L_eff/D_h ṁ|ṁ|/(2 ρ̄ A²), ṁ = −ṁ_B, L_eff = (L + L_add) max(l/H, 0.01).
- 마찰: Re = |ṁ| D_h/(ρ̄ ν A), s = 3x² − 2x³ (x = (Re − Re_lam)/(Re_tur − Re_lam)을 [0, 1]로 자름),
  f = (1 − s) K/Re + s f_Haaland(Re).
- 질량: M = ρ₀ A (L/H) l. 모드 0 (드러남, 부분 충전): ṁ_A = 0, dl/dt = ṁ_B H/(ρ₀ A L).
  모드 1 (잠김, AL > 0), 2 (넘침: 드러남, l ≥ H, ṁ_B > 0): ṁ_A = −ṁ_B, dl/dt = 0. 모드 3 (빈 관): ṁ_A = 0, dl/dt = 0.
- 모드 전환은 감시 함수 세 개 (모두 상승 교차)로 한다: AL 부호, min(l − H, ṁ_B)와 −ṁ_B, min(−l, −ṁ_B)와 ṁ_B.

## Simscape와 다른 점

- ρ₀: Simscape는 시작 평균 압력의 밀도로 정한다. Nuri는 그 압력을 매개변수 density_pressure_Pa로 받는다
  (회로망 시작 해를 부품 매개변수로 넘기는 장치가 없다).
- 수위 검사 (level_check), 잠긴 채 l ≠ H인 경고는 없다. l > H인 시작 수위는 생성자 오류다.

## 시험 모델

PF1 (늘 잠김), PF2 (잠김 → 1.5 s 드러남 → 약 2.4 s 넘침 → 다시 부분 충전 → 3.5 s 잠김).
회로와 기준해는 benchmarks/lib_fluid_systems/partially_filled_pipe_fixtures.jl.

## 합격 기준

- 탐침 기록 11개의 운동량 식 잔차 < 1e-4 Pa.
- 기준해 (이분법 + RK4, 블록 코드 안 씀)와 DOPRI5 rtol 1e-10에서 5e-8 이하.
- Simscape PF1, PF2와 bench_partially_filled_pipe.jl 한계 이하.
