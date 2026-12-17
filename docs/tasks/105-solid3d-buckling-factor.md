# 105 — 3D 선형 좌굴 하중 계수와 좌굴 자동 경고

작업 103 (`NuriSolid3D`)의 다음 작업이다. 검수 에이전트가 클라우드에서 직접 구현했다 (2026-12-17, 103 보고서의 추천을 사용자가 승인).

## 목표

작업 103의 큰 변형 자동 판단은 완전한 형상의 평형만 본다. 그래서 곧은 기둥이 좌굴 하중 아래에서 가까운 경우 (예: 0.9 P_cr)를 놓친다.
선형 좌굴 하중 계수 λ₁ (하중을 λ₁배하면 좌굴)을 구해 좌굴 위험을 자동으로 알린다.

## 구현할 것

1. `geometric_stiffness`: 선형 해의 응력으로 만든 기하 강성 K_σ.
2. `linear_buckling`: (K₀ + λ K_σ) φ = 0의 가장 작은 양의 λ. μ = 1/λ로 바꿔 부분 공간 반복 (12열, Rayleigh–Ritz).
3. `buckling_reason`: λ₁ ≤ 1 좌굴함, λ₁ < 10 경고 (초기 휨 증폭 1/(1 − 1/λ₁), EN 1993-1-1 5.2.1의 α_cr ≥ 10 기준), 그 밖은 걱정 없음.
4. `solve_static`·케이스 파일 설정 `analysis.buckling_check` = `"auto"` (기본, 계산) / `"on"` / `"off"`.
   결과는 `analysis.buckling_load_factor`로 기록한다 (경고면 이유가 "경고:"로 시작).
5. CalculiX `*BUCKLE` 기준값 (`benchmarks/calculix/solid3d_beams.jl`의 `column_buckling`).

## 합격 기준

- 단위 시험: K_σ 대칭, 정사각 기둥 λ₁ = λ₂ = 2, 인장이면 양의 λ 없음, 기록과 끄기.
- 벤치마크 `benchmarks/bench_solid3d_buckling.jl` B1~B5 (`docs/benchmarks.md` "3D 선형 좌굴").

## 범위 밖

초기 휨을 넣은 큰 변형 좌굴 후 해석 (호 길이법), 판·껍질의 국부 좌굴 검증, 동적 좌굴.
