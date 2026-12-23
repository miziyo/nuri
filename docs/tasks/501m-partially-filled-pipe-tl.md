# 501m Partially Filled Pipe (TL)

## 목표

Simscape Fluids Partially Filled Pipe (TL)을 `PartiallyFilledPipeTL`로 만든다. 원본은 보호된 파일이라
식은 PC Simscape 탐침 12개에서 찾았다 (docs/reports/501m-partially-filled-pipe-tl-probe.md).

## 식

포트 (A, B) (열액체 질량·에너지), A가 높이 차 H만큼 위. 입력 AL, 출력 수위 l. 상태 [l, T, p̃],
내부 미지수 [ṁ_A, Φ_A, T_cA, ṁ_B, Φ_B, T_cB]. 모드와 마찰 계수는 501l (IL)과 같다.

- 물성: 관 상태 p_I = (p_A + p_B)/2에서 ρ_I, ν_I = μ_I/ρ_I, u_I (마찰, 포트 대류).
  숨은 압력 p̃에서 ρ_M, u, c_p, α, β (정수압, 질량, 저장 항). dp̃/dt = α β dT/dt, p̃(0) = initial_pressure_Pa.
- 운동량: p_A − p_B + ρ_M g l = f L_eff/D_h ṁ|ṁ|/(2 ρ_I A²), ṁ = −ṁ_B.
- 포트 대류: Foundation (TL) 포트 식, 면적 A, 길이 척도 L/2 (5 D_h 한계), 나가는 흐름은 u_I.
- 에너지: c_v = c_p − α² T β/ρ_M, C = (A L l/H + 1e-4 A L) ρ_M c_v.
  - 모드 1, 2: C dT/dt = Φ_A + Φ_B + ṁ_A g l (모드 1이고 l < H이면 Φ_A를 뺀다).
  - 모드 0: dl/dt = ṁ_B H/(ρ_M A L), C dT/dt = Φ_B − ṁ_B u − p_A ṁ_B/ρ_M − ṁ_B g l.
  - 모드 3: dl/dt = dT/dt = 0.

## Simscape와 다른 점

- p̃(0): Simscape는 시작 평균 압력이다. Nuri는 매개변수 initial_pressure_Pa로 받는다 (nothing이면 대기압).
- 수위 검사 경고는 없다. 부분 충전인 채 잠긴 상태 (모드 1, l < H)의 에너지 식은 Simscape 기록을 그대로 따른다
  (A로 나가는 에너지를 관에서 빼지 않는다).

## 시험 모델

TPF1 (늘 잠김), TPF2 (잠김 → 1.5 s 드러남 → 2.48~2.70 s 넘침 → 3.5 s 부분 충전인 채 잠김). 물 표, 섞인 공기 0.5 %.
회로는 benchmarks/lib_fluid_systems/partially_filled_pipe_tl_fixtures.jl.

## 합격 기준

- 탐침 S3, O1, G1, G3, G4 재현: ṁ_B 상대 1.4e-8, 수위 1e-8 m, B 온도 7e-7 K 안.
- TPF1, TPF2: 기준해 (BDF rtol 1e-12)와 풀이기·허용 오차별 한계, Simscape와 TPF1 (2e-8, 3e-6 K), TPF2 (2e-7, 2e-5 K) 안.
- 케이스 파일 type `partially_filled_pipe_tl`.
