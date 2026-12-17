# 105 보고서

## 구현한 것

- `packages/NuriSolid3D/src/buckling.jl`: 기하 강성 `geometric_stiffness`, 부분 공간 반복 `linear_buckling`, 판단 이유 `buckling_reason`.
- `packages/NuriSolid3D/src/static_analysis.jl`: `solve_static`에 `buckling_check` 설정 (`analysis.buckling_check`, `analysis.buckling_load_factor` 기록). `StaticResult.buckling`.
- `packages/NuriSolid3D/src/case_solver.jl`: 케이스 `[analysis] buckling_check`.
- `benchmarks/bench_solid3d_buckling.jl` (B1~B5), `benchmarks/calculix/solid3d_beams.jl`에 `column_buckling` (`*BUCKLE`).
- 단위 시험 "선형 좌굴 하중 계수", 기존 시험은 판단 기록을 이름으로 찾게 고침.

## 테스트 결과

명령 (클라우드, julia 1.13.3): `julia --project=. packages/NuriSolid3D/test/runtests.jl` (65개 통과),
`bench_solid3d_buckling.jl` (15개 통과, 31 s), `bench_solid3d.jl` (39개 통과).

- B1 정사각 기둥 h = 0.05, 0.025, 0.0125: 오차 2.6e-3, 1.0e-3, 4.7e-4. 관측 차수 1.37, 1.09 (기준이 Euler 식이라 3D 효과·전단 보정 (~1e-3)이 섞여 차수는 참고만).
- B2 직사각 기둥: λ₁ = 2.00377 (2), λ₂ = 5.55499 (5.55556).
- B3 CalculiX 2.24 `*BUCKLE` 2.005445와 상대 차 −8.4e-4.
- B5 λ = 20.02 (경고 없음), 3.337, 1.112 (경고), 0.667 (좌굴함). 부분 공간 반복은 4~5번에 수렴.

## 명세와 다른 점

없음.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| K_σ는 부호가 정해지지 않아 거듭제곱법이 음의 μ (하중 반대 방향 좌굴)로 갈 수 있음 | 압축·인장이 섞인 응력 | 12열 부분 공간에 양·음 μ를 함께 두고 양의 μ만 고름 | 해결 |
| 경고 문턱 선택 | 완전한 기둥은 큰 변형 해석으로도 좌굴을 보지 못함 | 설계 기준 EN 1993-1-1 5.2.1 (α_cr ≥ 10이면 1차 해석 허용)을 씀. 경고만 하고 해석 방식은 바꾸지 않음 | 받아들임 |

## 질문

없음.
