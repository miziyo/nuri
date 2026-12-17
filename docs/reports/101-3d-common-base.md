# 101 보고서

## 구현한 것

- `packages/NuriCore/src/auto_settings.jl`: 자동 설정 층. `SettingDecision`, `DecisionLog`, `decide_setting!` (`"auto"` → 규칙이 값과 이유를 정함), `decision_report`.
- `packages/NuriGeometry/` (새 패키지)
  - `vec3.jl`: 점·벡터 연산, `BoundingBox`.
  - `shapes.jl`, `csg.jl`: 부호 거리 도형 (구, 상자, 원기둥, 이동)과 합·교·차집합.
  - `stl.jl`: ASCII·이진 STL 읽기, ASCII 쓰기, 가장 가까운 삼각형 거리 + 일반화 감김수 부호.
  - `sample_grid.jl`, `distance_transform.jl`, `sampled_sdf.jl`: 표본 격자, 정확한 유클리드 거리 변환, 표본 도형.
  - `surface_patches.jl`: 점 근처 매끄러운 조각 수 (모서리 판단)와 조각의 정확한 곡률.
  - `features.jl`: 열기·닫기로 특징 찾기, 보호 영역, `defeature`, `plan_defeaturing!` (auto는 검증 전 추천만).
  - `shape_table.jl`: 케이스 파일의 `[geometry]`.
- `packages/NuriGrid3D/` (새 패키지)
  - `octree.jl`: 정수 번호 옥트리, 면 이웃, 세분화, 2:1 균형.
  - `refinement.jl`: 형상 기준 세분화 (경계 칸은 표면 단계, 곡률이 큰 곳과 모서리만 더).
  - `cut_cells.jl`: 칸 상태, 부피 비율, 작은 조각 합치기.
  - `vtk.jl`: VTK legacy ASCII.
  - `case_solver.jl`: `prepare_grid3d`, CLI 솔버 `grid3d_prepare`, 자동 설정 (`root_cells`, `surface_level`, `max_level`, `feature_radius`).
- `benchmarks/bench_grid3d_base.jl` (G1~G4), `examples/grid3d/plate_hole.toml`, `bin/nuri.jl`에 `using NuriGrid3D`.

## 테스트 결과

명령 (클라우드, conda-forge julia 1.13.4): 각 패키지 `test/runtests.jl`과 벤치마크 파일을 `julia --project=.`로 실행.

- NuriGeometry 93개, NuriGrid3D 10,751개, NuriCore 자동 설정 11개 통과.
- G1 STL 상자 거리 최대 오차 5.6e-17 m.
- G2 구 부피 상대 오차: 단계 2 3.3e-4, 3 5.0e-5, 4 3.8e-5, 5 8.8e-6 (고립 조각 0). 부분 칸 표본 (8³) 때문에 차수가 고르지 않아 관측 차수는 판정에 쓰지 않는다.
- G3 판 + 구멍: 형상 기준 3,141칸, 균일 최대 단계 227,645칸 (비 0.014).
- G4 특징: 작은 구멍 2, 돌기 1을 찾음, 큰 구멍 제외, 하중 면 옆 구멍 보호, auto에서도 지운 특징 0.
- 예제 `plate_hole.toml`: 자동 설정으로 11,184칸, 최대 단계 4 (작은 구멍 곡률 50 1/m 때문). 추천된 작은 구멍을 지우면 9,210칸, 최대 단계 2.

## 명세와 다른 점

- 열전도 작업 102의 요청으로 `plan_defeaturing!`에 `impacts` (특징 번호 → `FeatureImpact(추정 영향, 신뢰)`)와 `impact_threshold` (기본 1%)를 더했다. 영향 추정이 없으면 깃발과 상관없이 `"auto"`를 추천으로 낮춘다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 판 모서리 4개가 "얇은 돌기"로 잡힘 | 열기는 직각 모서리도 둥글게 깎는다 | 깊이 ≥ (√3 − 1) r + 2h인 핵이 있는 성분만 특징 | 해결 |
| 지운 형상에서 자동 설정이 바뀜 (가장 긴 변 1.18 m) | 표본 도형의 상자가 넓힌 표본 격자 전체였다 | 안 점을 담는 상자로 줄임 | 해결 |
| 지운 형상의 표면이 계단이라 곡률이 커져 최대 단계가 올라감 | 형상 전체를 표본 도형으로 바꿨다 | 원래 형상에서 특징 영역만 빼거나 더함 (CSG) | 해결 |
| 큰 구멍 테두리 (뾰족한 모서리) 곡률이 매끄러운 곡률로 잡혀 최대 단계가 올라감 | 차분 라플라시안은 모서리와 몸 안의 중심축 꺾임을 건너면 커진다. 두 간격 비, 법선 꺾임 판정은 경우에 따라 틀림 | 기본 도형과 CSG는 조각 수로 모서리를 판단하고 곡률은 도형 식으로 정확히 계산. STL·표본 도형만 차분 | 해결 (STL은 모서리 판단 없음: 받아들임) |
| 해석 전이라 defeaturing 영향 추정이 없음 | 영향은 해석 해와 쌍대 해가 필요 | 열전도 작업에서 만든다. 그 전에는 auto도 추천만 | 결정 대기 (열전도 작업) |

## 질문

없음.
