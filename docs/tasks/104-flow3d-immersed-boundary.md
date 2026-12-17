# 104 — 3D 비압축성 유동: 엇갈림 직교 격자 + 경계 자료 몰입법 (BDIM)

먼저 `ROADMAP.md`의 "3D 자동 해석 방식"과 프로젝트 파일 `plans/3d-auto-analysis-plan.md`를 읽는다.
이 작업은 검수 에이전트가 클라우드 Julia (conda-forge julia 1.13.4)로 직접 구현했다 (2026-12-17 스레드 "3D 유동 몰입 경계 해석 구현").
공통 기반 (101)의 `NuriGeometry` 형상과 `NuriCore` 자동 설정 층을 그대로 쓴다. `NuriGeometry`, `NuriGrid3D`는 고치지 않는다.

## 목표

사용자가 형상 (SDF)과 유입·벽 조건만 주면 격자 없이 3D 비압축성 층류를 푼다. 설정마다 `"auto"`를 쓸 수 있고, 툴은 고른 값과 이유를 기록한다.

## 구현할 것 (새 패키지 `NuriFlow3D`)

1. 균일 엇갈림 (MAC) 격자 `StaggeredGrid`: 압력은 칸 중심, 속도 성분 d는 d 방향 아래 면. 유령 칸 한 겹.
2. 영역 경계 조건: `VelocityBC` (벽, 움직이는 벽, 유입; 상수 또는 함수), `SlipBC`, `OutflowBC` (∂u/∂n = 0 + 유출 면 질량 보정). 압력 보정은 모든 경계에서 Neumann.
3. 대류·확산: 보존형 유한 체적. `QuickScheme` (기본), `CentralScheme`.
4. 압력: ∇·(μ₀∇φ) = ∇·u*를 다중격자 전처리 켤레 기울기법으로 푼다. 거친 층 계수는 전도도 병렬 합, 짝수 방향만 묶는다 (얇은 영역).
5. 시간 전진: Heun 예측-보정, 단계마다 경계 조건 → BDIM → 투영. 보정 단계는 u = ½(u* + B(u⁰ + dt·r(u*)))로, BDIM을 한 번만 건다 (WaterLily 순서). 시간 간격 dt = CFL / (Σ max|u_d|/h + 6ν/h²).
6. 몰입 경계: BDIM (Weymouth·Yue 2011, 2차 보정 Maertens·Weymouth 2015). 커널 반폭 ε = h. 정지한 몸.
7. 결과: 점 보간 (속도, 압력), 몸 표면 힘 (부드러운 델타 + 유체 쪽 외삽), 검사 체적 힘 (기본, 상자는 영역 벽까지 늘 수 있음), 표면 압력, VTK. `report.force_method = "surface"`로 표면 적분을 고를 수 있다.
8. 케이스 솔버 `flow3d`: 자동 설정 `grid.cell_size` (몸의 가장 얇은 변에 칸 16개, 없으면 영역 짧은 변에 32개), 칸 수 8의 배수 맞춤 (`grid.dims`, 옮긴 끝 기록), `time.scheme` (칸 Péclet 수 > 2이면 QUICK), `time.cfl` (0.5), `time.end_time`, `time.steady_tolerance`, `time.initial` (유입 속도로 시작). 보고값: 힘, 힘 계수, 탐침, 압력 차이.

## 합격 기준

- 단위 시험: 커널 끝값과 단조성, 압력 풀이기 제조해 2차 수렴 (격자 3개), 닫힌 상자 유량 0과 유출 보정, 자유 흐름 보존, 몸 안 속도 ≈ 0, 표면 적분 겉넓이, 케이스 실행과 판단 기록.
- 벤치마크 `benchmarks/bench_flow3d.jl` (빠름): Kovasznay 유동 격자 3개 관측 차수 ≥ 1.7 (QUICK).
- 긴 벤치마크 (`benchmarks/long_flow3d_*.jl`, `run.jl`에 들지 않음):
  - 3D 뚜껑 공동 Re 100·1000, 64³: OpenFOAM simpleFoam (같은 격자) 중심선 차이 ≤ 2% U.
  - 구 Re 100: OpenFOAM (snappyHexMesh, 같은 영역) C_D 차이 ≤ 3%. 문헌값 (Johnson·Patel 1999, 1.087)은 출력만.
  - DFG 3D-1Z: c_D ∈ [6.05, 6.25], Δp ∈ [0.165, 0.175] Pa (Schäfer·Turek 1996 표 7).

## 범위 밖

옥트리 위 유동 (지금은 균일 격자, 다음 작업), 움직이는 몸, 난류 모형, 자유 수면, 열 연성, GPU, 영향 기준 defeaturing의 유동 쌍대 해.
