# 102 보고서

## 구현한 것

- `packages/NuriHeat3D/` (새 패키지)
  - `linear_solver.jl`: IC(0) 전처리 (음의 피벗이면 대각 이동 후 재시도)와 PCG `solve_spd`.
  - `implicit_region.jl`: 형상을 원자 (평면, 원기둥 옆면, 그 밖 도형)와 논리식 (And, Or, Not)으로 나눔. 칸 안에서 논리식 줄이기, 참 경계 판정, 표본 도형 가속 (`BoxedSampledShape`).
  - `cut_quadrature.jl`: 잘린 칸 적분. 칸 상태 3값 판정, 쿤 6사면체 분할, 원자마다 선형 자르기 (모서리 정확), 칸 면과 맞닿은 평면의 가우스 면 적분, 경계 조건 영역으로 면 삼각형 자르기.
  - `q1_space.jl`: Q1 공간, 매달린 절점 묶음 (가장 굵은 잎 칸 보간, 전이적으로 풀어 희소 묶음 행렬 C), 작은 조각 절점 외삽 (θ < 0.25), 점 값·기울기 계산.
  - `heat_problem.jl`: 경계 선택자 (`AllBoundary`, `RegionSelector`, `PredicateSelector`), 조건 (`TemperatureBC`, `HeatFluxBC`, `ConvectionBC`), `HeatProblem3D`.
  - `assembly.jl`: 강성·질량 조립, 대칭 Nitsche (β = 20), Robin, 열유속, K = CᵀK̂C.
  - `heat_mesh.jl`: 열전도용 옥트리 (몸 안 최소 단계 + 형상 기준 세분화).
  - `solvers.jl`: 정상 풀이, BDF2 비정상 풀이 (첫 단계 후방 오일러).
  - `errors.jl`: L2, H1 반노름 오차 (`NuriCore.l2_error`에 메서드 추가), 관측 차수.
  - `goals.jl`: 영역 평균 온도 목표와 쌍대 해.
  - `goal_refinement.jl`: 기울기 복원 곱 지시자, Dörfler 표시, 보수적 오차 추정, `solve_goal_adaptive`.
  - `defeaturing_impact.jl`: 특징 영향 추정 (구멍: 경계 잔차, 돌기: 국부 Dirichlet 연장 문제), 나머지 상한 E(u₀)E(z₀)/k.
  - `defeaturing_plan.jl`: 지움 → 추정 → 되살림 반복, 누적 상한, `NuriGeometry.plan_defeaturing!`에 영향 전달.
  - `case_solver.jl`: CLI 솔버 `heat3d_steady`, `heat3d_transient`, 자동 격자 설정 (몸 두께는 가장 깊은 안 점 깊이로 잼).
- `packages/NuriGeometry/src/features.jl`: `AUTO_DEFEATURING_VALIDATED = true` (함정 벤치마크 통과). 시험은 검증 전 경로를 내부 함수로 검사하도록 고침.
- `benchmarks/bench_heat3d.jl` (H1~H5), `benchmarks/bench_heat3d_defeaturing.jl` (D1~D3), `benchmarks/calculix/heat3d_plate_hole/` (Gmsh 형상, CalculiX 입력 생성 스크립트).
- `examples/heat3d/`: `plate_hole_steady.toml`, `plate_hole_transient.toml`, `chip_plate_defeaturing.toml`. `bin/nuri.jl`에 `using NuriHeat3D`.

## 테스트 결과

명령 (클라우드, conda-forge julia 1.13): 패키지마다 `julia --project=packages/<이름> -e "using Pkg; Pkg.test()"`, 벤치마크 파일은 `julia --project=.`로 실행.

- NuriHeat3D 42개, NuriGeometry 95개, NuriGrid3D 10,751개 통과. 벤치마크 101 (16개), 102 H1~H5 (12개), D1~D3 (28개) 통과.
- H1 정상 MMS (구, 단계 2~4):
  - Dirichlet L2 4.86e-4, 1.09e-4, 2.56e-5 → 차수 2.15, 2.09. H1 차수 0.99, 1.00.
  - Robin L2 4.15e-4, 8.94e-5, 2.00e-5 → 차수 2.21, 2.16. H1 차수 0.98, 0.99.
- H2 비정상 MMS (BDF2): L2 1.55e-4, 3.42e-5, 7.90e-6 → 차수 2.18, 2.11.
- H3 패치 시험 (매달린 절점 1,602개): L2 4.5e-8.
- H4 CalculiX 비교 (측정점 4개 최대 오차): 단계 2 0.118 K, 3 0.048 K, 4 0.016 K (상대 0.004%).
- H5 목표 기준 세분화: 9단계, 30,439칸에서 수렴. 목표 308.5853 K, 외삽 기준과 차이 0.0062 K. 같은 정확도의 균일 단계 4는 213k칸.
- D 함정 벤치마크 (같은 옥트리 17,443칸, 목표 상승 13.49 K):

| 특징 | 실제 영향 | 추정 R | 상대 상한 | 추정/실제 | 판단 |
|---|---|---|---|---|---|
| 탭 (단열, 큼) | −0.0017 K (−0.01%) | −0.0022 K | 0.04% | 1.29 | 지움 |
| 먼 구석 구멍 | 0.0010 K (0.01%) | −0.0007 K | 0.03% | −0.66 | 지움 |
| 얇은 핀 (대류) | −1.44 K (−9.7%) | −2.64 K | 33% | 1.83 | 남김 (함정) |
| 슬롯 (열 경로) | 0.67 K (5.2%) | 0.31 K | 66% | 0.46 | 남김 (함정) |
| 냉각 채널 (대류) | −7.23 K (−35%) | −19.0 K | 153% | 2.63 | 남김 (함정) |
| 칩 옆 구멍 | — | — | — | — | 남김 (보호) |

  누적 상한 0.072%, 지운 형상의 목표값 변화 0.0055%. 판단 시간 약 40초 (반복 2회).
- 예제: `plate_hole_steady.toml` 자동 설정 9,730칸, 측정점 오차 ≤ 0.07 K (CalculiX 대비). `chip_plate_defeaturing.toml` 자동 설정 19,180칸, 탭·먼 구멍만 지움.

## 명세와 다른 점

- `NuriGeometry`는 깃발 한 줄 (`AUTO_DEFEATURING_VALIDATED`)과 그 시험만 바꿨다 (코디네이터 승인). 공개 경로의 검증 전 동작은 내부 함수 `decide_defeaturing!(…, false)`로 시험한다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 상자 모서리에서 면적 4% 손실, MMS 1차 수렴 | φ 하나로 선형 자르면 모서리가 깎임 | 원자마다 선형 자르기 (`ImplicitRegion`) | 해결 |
| 칸 면과 맞닿은 상자 면이 빠짐 | 반올림으로 요소가 비활성 | 스냅 (1e-10 h)과 맞닿은 면의 가우스 면 적분 | 해결 |
| 열유속 영역이 칸 일부만 덮으면 O(h) 면적 오차 | 적분점 하나로 영역 판정 | 조건 영역으로 면 삼각형 자르기 | 해결 |
| 경계 선택 허용 오차 0.25h가 모서리 근처 점을 잘못 고름 | 선택 상자가 이웃 면까지 닿음 | 기본 1e-6 h | 해결 |
| 퇴화 사면체에서 특이 행렬 | 기울기를 3×3 풀이로 구함 | 외적 공식, 기울기 0 사면체 버림 | 해결 |
| 조립·공간 만들기가 느림 (16초, 표본 도형 25초) | 경계 조건 찾기 반복, 표본 도형 보간 | 조건 번호 캐시, 함수 장벽 디스패치, 상자 밖 빠른 거리, 논리식 줄이기 (0.5초, 2초) | 해결 |
| 비율 외삽 멈춤이 오차를 작게 봄 | 수렴이 단조롭지 않음 | 최근 세 변화의 최댓값 × 2 | 해결 |
| 특징 하나씩 지운 "실제 영향"에 격자 차이가 섞임 (구멍 3.6%) | 형상마다 다른 옥트리 | 원래 형상 옥트리 하나로 모두 풂 | 해결 |
| 누적 상한 때문에 되살린 특징이 최종 판단에서 다시 지워질 수 있음 | 개별 상한만 넘김 | 되살릴 때의 누적 상한을 넘김 | 해결 |
| 핀 달린 판에서 자동 격자가 너무 굵음 (h 6 mm, 판 10 mm) | 상자의 가장 짧은 변으로 두께를 잼 | 2 × 가장 깊은 안 점 깊이도 봄 | 해결 |
| 추정 R이 실제와 최대 2.6배 다름 (냉각 채널) | 1차 추정 (선형화)이라 영향이 크면 덜 맞음 | 판단은 상한 (|R| + 나머지)으로 함. 큰 영향 특징은 어차피 남김 | 받아들임 |
| 온도 경계에 닿은 특징 | 추정식이 Neumann·Robin 특징만 다룸 | 믿을 수 없음으로 남김 | 받아들임 |
| CalculiX 구멍 중간 절점이 원 위에 없음 | `SecondOrderLinear = 1` | `SecondOrderLinear = 0` | 해결 |

## 질문

없음.
