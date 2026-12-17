# 101 — 3D 공통 기반: 형상, 자동 격자, 잘린 칸, 특징 찾기, 자동 설정 층

먼저 `ROADMAP.md`의 "3D 자동 해석 방식"과 프로젝트 파일 `plans/3d-auto-analysis-plan.md`를 읽는다.
이 작업은 검수 에이전트가 클라우드 Julia (conda-forge julia 1.13.4)로 직접 구현했다 (2026-12-17 사용자 승인 "나쁘지 않네 괜찮은듯").

## 목표

열전도·구조·유동 작업이 같이 쓰는 기반을 만든다. 사용자는 격자를 만들지 않는다. 설정마다 `"auto"`를 쓸 수 있고, 툴은 고른 값과 이유를 기록한다.

## 구현할 것

1. `NuriCore` 자동 설정 층 (`auto_settings.jl`): `SettingDecision` (이름, 값, 방식 `:user`/`:auto`/`:suggest`, 이유, 추정 영향), `DecisionLog`, `decide_setting!` (`"auto"`이면 규칙을 불러 값과 이유를 정함), `decision_report`.
2. 새 패키지 `NuriGeometry`:
   - 부호 거리 도형 (안 음수): `Sphere`, `Box`, `Cylinder` (임의 축), `Translated`, CSG `ShapeUnion` (min), `ShapeIntersection` (max), `ShapeDifference` (max(a, −b)).
   - STL (ASCII, 이진) 읽기·쓰기, `TriangleMesh`: 거리 = 가장 가까운 삼각형, 부호 = 일반화 감김수 > 1/2.
   - 표본 격자, 정확한 유클리드 거리 변환 (Felzenszwalb–Huttenlocher), 격자 값 도형 `SampledShape` (3선형 보간).
   - 특징 찾기 `detect_features`: 형태학 열기 (돌기)와 닫기 (구멍), 깊이 ≥ (√3 − 1) r + 2h인 핵이 있는 연결 성분만 특징 (직각 모서리 둥글림과 구별). 보호 영역 `ProtectedRegion`에서 여유 거리 안의 특징은 보호.
   - `defeature` (보호 특징은 오류), `plan_defeaturing!`: `"off"`, `"suggest"`, `"auto"`. `AUTO_DEFEATURING_VALIDATED = false`인 동안 `"auto"`는 `"suggest"`로 낮춘다.
   - 케이스 형상 표 `shape_from_table` (`[geometry]`의 `stl`, `[[geometry.shapes]]`의 `operation`).
3. 새 패키지 `NuriGrid3D`:
   - 정수 번호 옥트리 (뿌리 칸 배열), 면 이웃 (같거나 큰 칸 하나, 작은 칸 여러 개), `refine!`, 면 2:1 `balance!`.
   - 형상 기준 세분화 `GeometricRefinement`: 경계 후보 |φ(c)| ≤ (√3/2)h는 `surface_level`까지, 그 뒤 h|Δφ(p)| > `curvature_tolerance`인 칸만 `max_level`까지 (p는 경계 투영점).
   - 잘린 칸 `cut_cell_grid`: 상태 (안, 밖, 경계), 부피 비율 (m³ 부분 칸 중점 규칙), 작은 조각 합치기 (θ < 문턱이면 뿌리가 있는 면 이웃 가운데 θ가 가장 큰 칸의 뿌리, 층마다 되풀이).
   - VTK legacy ASCII 쓰기, `prepare_grid3d` (자동 설정: `root_cells`, `surface_level`, `max_level`, `defeaturing.feature_radius`), CLI 솔버 `grid3d_prepare`.

## 합격 기준

- 단위 시험: 각 도형의 정확한 거리, CSG 부호, STL 왕복과 이진 읽기, 거리 변환, 특징 찾기 (작은 구멍·돌기 찾음, 큰 구멍·상자·구는 특징 없음), 보호 규칙, `"auto"`의 추천 낮춤, 옥트리 이웃과 2:1 균형, 평평한 면이 표면 단계에서 멈춤, 작은 조각 합치기 불변식, 케이스 파일과 CLI.
- 벤치마크 `benchmarks/bench_grid3d_base.jl` G1~G4 (`docs/benchmarks.md` "3D 공통 기반").

## 범위 밖

해석 (열전도·구조·유동), 목표 기준 세분화와 영향 추정 (열전도 작업에서), 좁은 틈 기준 세분화, 옥트리 칸의 빠른 거리 계산 (STL은 삼각형을 모두 본다), 뷰어 형식 내보내기 (뷰어 작업과 맞춘다).
