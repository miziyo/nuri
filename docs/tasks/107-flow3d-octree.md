# 107 — 3D 유동: 옥트리 배경 격자 위 유동 (1차)

먼저 `docs/tasks/104-flow3d-immersed-boundary.md`, `docs/tasks/106-flow3d-unsteady-moving-body.md`를 읽는다.
이 작업은 검수 에이전트가 클라우드 Julia로 직접 구현했다 (2026-12-18 스레드 "3D 유동에 움직이는 물체와 비정상 흐름 넣기").
`NuriFlow3D`에 옥트리 풀이기를 더한다. `NuriGrid3D`의 `Octree` (잎 집합, `refine!`, `balance!`, `face_neighbors`)를 그대로 쓰고 고치지 않는다.

## 목표

몸 근처만 가는 칸을 쓰는 옥트리 격자로 같은 정확도를 훨씬 적은 칸과 시간에 얻는다 (ROADMAP "3D 자동 해석 방식"의 옥트리 배경 격자).

## 구현할 것

1. `octree_mesh.jl`: `OctreeFlowMesh` (잎 칸 목록, 면 목록: 같은 크기 면, 굵은·가는 칸 면은 가는 칸 면마다 하나, 영역 경계 면),
   `locate_cell`, `refine_near_body` (몸 둘레 `band_cells`겹을 가장 가는 단계로), `refine_box!` (후류 같은 상자).
2. `octree_poisson.jl`: 대칭 행렬 Σ w_f (φ_n − φ_c), w_f = μ₀_f A_f / d_f. 굵은·가는 칸 면의 거리는 두 중심의 축 방향 거리.
   집합 다중격자 (옥트리 부모 단위 묶음, 뿌리 아래로 2 × 2 × 2 묶음, 거친 층 A_c = ½ PᵀAP, 대칭 Gauss–Seidel) 전처리 켤레 기울기법.
3. `octree_flow.jl`: 칸 중심 속도 + 면 수직 속도, 근사 투영 (Almgren·Bell·Szymczak 1996), Heun 예측-보정,
   칸 중심 BDIM (μ₀, μ₁ n, Green–Gauss 기울기), 대류 보간 (중심, 선형 풍상), 가장 작은 칸 기준 시간 간격.
4. `octree_forces.jl`: 점 보간 (칸 값 + 기울기), 검사 체적 힘 (칸 합집합 둘레 면의 운동량 플럭스), 비정상 힘 기록.
5. `octree_case.jl`: `[grid] type = "octree"`, `cell_size` (가장 가는 칸), `levels`, `band_cells`, `[[grid.refine_boxes]]`.
   정상과 비정상 (`time.mode`), 보고값은 균일 격자 케이스와 같다 + `cells`.

## 합격 기준

- 단위 시험: 칸 부피 합 = 영역 부피, 칸마다 각 쪽 면 넓이 합 = h², 압력 풀이기 제조해 (격자 3개, 관측 차수 > 1.2, 반복 < 150),
  자유 흐름 보존, 몸이 있는 케이스 실행 (칸 수가 같은 h의 균일 격자보다 적음).
- 긴 벤치마크 (`benchmarks/long_flow3d_octree.jl`, `run.jl`에 들지 않음):
  - 구 Re 100: 몸 근처 D/16에서 OpenFOAM C_D (1.1023)과 3% 안. 칸 수와 시간을 균일 격자 (104, D/12)와 비교해 적는다.
  - DFG 3D-1Z: 원기둥 둘레 H/64에서 c_D ∈ [6.05, 6.25]. 균일 격자 H/64 (104, 58분)와 시간 비교.

## 범위 밖 (다음 작업)

움직이는 몸 (옥트리를 시간마다 다시 나누기), 칸마다 다른 시간 간격, 굵은·가는 칸 면의 2차 정확 플럭스, 스레드 병렬 압력 풀이기, 곡률·좁은 틈 기준 세분화.
