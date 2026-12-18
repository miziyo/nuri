# 106 — 3D 유동: 비정상 흐름의 힘 기록과 움직이는 몸

먼저 `docs/tasks/104-flow3d-immersed-boundary.md`와 `docs/reports/104-flow3d-immersed-boundary.md`를 읽는다.
이 작업은 검수 에이전트가 클라우드 Julia로 직접 구현했다 (2026-12-18 스레드 "3D 유동에 움직이는 물체와 비정상 흐름 넣기").
`NuriFlow3D`만 고친다. `NuriGeometry`, `NuriGrid3D`, 1D 패키지는 고치지 않는다.

## 목표

104의 정상 해석에 두 가지를 더한다.

1. 비정상 흐름: 끝 시각까지 풀며 몸이 받는 힘을 단계마다 기록하고, 최댓값·최솟값·평균·진동수 (Strouhal 수)를 낸다.
2. 움직이는 몸: 정해진 강체 운동 (병진 진동, 등속 병진, 등속 회전)을 하는 몸 주위 흐름을 BDIM으로 푼다 (일방 연성).

## 구현할 것

1. `motion.jl`: `RigidMotion` (s(t) = U₀ t + A sin 2πft, 회전 Ω), `MovingShape` (시각 t의 부호 거리), 몸 위 점 속도 V = ṡ + Ω × r.
2. `body.jl`: `update_moving_body!`: 지난 영역을 유체로 되돌리고 몸 근처 (상자 + ε + 2h)만 μ₀, μ₁, V를 다시 잰다.
3. `poisson.jl`: `update_coefficients!`: μ₀가 바뀌면 모든 다중격자 층 계수를 다시 만든다.
4. `simulation.jl`: 단계 시작에서 몸을 tⁿ⁺¹ 위치로 옮긴다 (`move_body!`, WaterLily 순서).
5. `transient.jl`: `TransientForceRecorder` (검사 체적 운동량 수지 + 시간 변화 항 + 몸 안 "유체" 운동량 ρ V_b s̈, 기록 시각 tⁿ⁺¹ᐟ²), `run_transient!`, `oscillation_statistics`.
6. `forces.jl`: 표면 적분에서 몸 표면 속도를 뺀 상대 속도로 점성 응력을 잰다. `surface_moment` (모멘트).
7. `case_solver.jl`: `time.mode` ("steady", "transient", "auto"), `time.statistics_start`, `[motion]` 표, 포물선 유입의 `profile_axes` (2D 경우)와 `time_profile` (사인 유입), `output.history` (힘 기록 CSV), 보고값 `*_max`, `*_min`, `*_mean`, `frequency_y_hz`, `strouhal_y`. 움직이는 몸의 자동 CFL.

## 합격 기준

- 단위 시험: 강체 운동학 (몸 좌표 왕복, 점 속도와 가속도의 수치 미분), 몸과 함께 흐르는 균일 흐름이 바뀌지 않음 (갈릴레이 변환, 힘 ≈ 0), 회전하는 구의 몸 안 강체 회전과 모멘트 방향, 진동 통계, 사인 유입 케이스와 힘 기록 CSV.
- 긴 벤치마크 (`run.jl`에 들지 않음):
  - DFG 2D-2 (Re 100, z 칸 2개 + 미끄럼 벽): c_D,max ∈ [3.22, 3.24], c_L,max ∈ [0.99, 1.01], St ∈ [0.295, 0.305] (Schäfer·Turek 1996)에 가장 가는 격자가 3% 안.
  - DFG 3D-3Z (사인 유입, Re 0 → 100 → 0): c_D,max 3.2978, c_L,min −0.0110 (Bayraktar·Mierka·Turek 2012, FeatFlow 가장 가는 격자). c_D,max 3% 안.
  - DFG 3D-2Z (일정 유입, Re 100): 출력만 (원 논문이 믿을 만한 기준 해가 없다고 적음). 구간 c_D,max 3.29–3.31, St 0.29–0.35와 비교해 적는다.
  - 진동하는 구 (정지 유체, 작은 진폭): 비정상 Stokes 해석해 (Landau·Lifshitz §24)의 저항 계수와 관성 계수에 가장 가는 격자가 5% 안, 격자 3개 관측 차수.
  - 제자리 회전하는 구: Stokes 모멘트 −8πμR³Ω (구 용기 보정)에 5% 안.

## 범위 밖

몸과 유체의 양방향 연성 (유체 힘으로 몸 운동 풀기), 변형하는 몸, 옥트리 위 유동 (다음 작업), 난류.
