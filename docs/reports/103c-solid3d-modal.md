# 103c. 구조: 고유 진동 해석: 보고서

## 구현한 것

- `packages/NuriSolid3D/src/eigen_solver.jl`: 가장 작은 고윳값 풀이 `smallest_eigenpairs` (블록 크릴로프, 이동 후 역행렬). 끝나면 행렬의 음의 피벗 수로 빠뜨린 고윳값이 있는지 센다.
- `packages/NuriSolid3D/src/modal.jl`: 질량 행렬 `assemble_mass`, 진동 풀이 `solve_modes`, 결과 `ModalResult`.
- `packages/NuriSolid3D/src/modal_case.jl`: 케이스 솔버 `solid3d_modal`.
- `packages/NuriSolid3D/src/multifrontal_solver.jl`: 오른쪽 변 여러 개를 한 번에 푼다.
- `packages/NuriSolid3D/src/vtk.jl`: 모드 모양을 `mode_1`, `mode_2`, …로 쓴다.
- `SolidProblem`: 고정이 없어도 되는 `allow_free`, 형상 밖 가중치 `fictitious_weight`를 기억한다.
- 예제 `examples/solid3d/plate_hole_vibration.toml`, 시험 `test/modal_test.jl`, 벤치마크 `benchmarks/bench_solid3d_modal.jl`, CalculiX 입력 `benchmarks/calculix/solid3d_modal/`.

## 테스트 결과

`julia --project=. benchmarks/bench_solid3d_modal.jl` (13개 통과, 약 32초):

| 벤치마크 | 결과 |
|---|---|
| V1 상자 1 × 0.8 × 0.6 m, 진동수 10개의 최대 오차 (h = 0.2, 0.1, 0.07 m) | 3.8e-3, 2.9e-4, 7.1e-5. 관측 차수 3.69, 3.96 |
| V2 누르는 기둥 (ω/ω₀)², P/P_cr = 0.25, 0.5, 0.9 | 0.7642, 0.5199, 0.1079 (이론 0.7641, 0.5196, 0.1076) |
| V3 구멍 뚫린 판, 요소 5 mm, 진동수 6개의 최대 차이 | 고정 0.08 %, 자유 0.05 %, 당김 0.08 %, 누름 0.08 % |

| 시험 | 결과 |
|---|---|
| NuriSolid3D 시험 | 통과 (2126) |
| 구조 벤치마크 (`bench_solid3d`, `_buckling`, `_defeaturing`) | 통과 (62, 15, 40) |
| 정리 규칙 (`test/cleanup.jl`) | 통과 |

예제는 `nuri.jl run` 전체가 약 8초다 (스레드 2개, 번역한 코드를 저장한 뒤).

## 명세와 다른 점

없음.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| CalculiX에서 당긴 판의 첫 진동수가 880 Hz가 아니라 771 Hz로 나옴 | CalculiX의 압력 하중은 면을 따라 방향이 돈다 | 방향이 변하지 않는 절점 힘으로 바꿔 비교함 | 해결 |
| 고윳값 풀이가 끝나지 않음 (자유도 2천에서 2분 넘게) | 스레드마다 푸는 작은 행렬 계산이 BLAS 스레드와 서로 막음 | 오른쪽 변 8개를 행렬로 묶어 한 번에 풂 | 해결 |
| 형상 밖 가상 영역에 질량을 주면 그곳만 흔들리는 가짜 모드가 생길 수 있음 | 가상 영역의 강성과 질량이 같은 비율로 작아서 진동수가 실제 재료와 비슷함 | 맞춘 적분에서 요소 전체의 적분을 빼 형상 안의 질량만 남김 | 해결 (미리 막음) |

## 알려진 한계

- 하중의 방향은 변하지 않는다고 본다. 면을 따라 도는 압력의 효과는 없다.
- 감쇠와 외부 진동에 대한 응답은 없다.
- 요소 크기 확인은 같은 순서의 진동수끼리 비교한다. 두 진동수가 아주 가까워 순서가 바뀌면 오차를 실제보다 작게 볼 수 있다.

## 질문

없음.
