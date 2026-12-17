# 104 보고서

## 구현한 것

새 패키지 `packages/NuriFlow3D/` (공통 기반 101의 `NuriGeometry` 형상과 `NuriCore` 자동 설정 층을 그대로 쓴다):

- `grid.jl`: 균일 엇갈림 (MAC) 격자 `StaggeredGrid`, 유령 칸 한 겹, z 층 단위 스레드 실행 `threaded_slabs`.
- `boundary.jl`: `VelocityBC` (벽, 움직이는 벽, 유입; 상수 또는 함수), `SlipBC`, `OutflowBC` (∂u/∂n = 0 + 질량 보정).
- `convection_diffusion.jl`: 보존형 유한 체적 대류·확산. `QuickScheme`, `CentralScheme`.
- `poisson.jl`: 변수 계수 압력 방정식, 다중격자 전처리 켤레 기울기법. 짝수 방향만 묶는 거친 층 (얇은 영역).
- `body.jl`: BDIM (Weymouth·Yue 2011, Maertens·Weymouth 2015) 계수 μ₀, μ₁ n과 속도 갱신.
- `simulation.jl`: Heun 예측-보정 + 투영, 안정 시간 간격, 정상 판정 (`run_until_steady!`).
- `forces.jl`: 점 보간, 몸 표면 힘 (부드러운 델타 + 유체 쪽 외삽), 검사 체적 힘, 표면 압력.
- `output.jl`: VTK STRUCTURED_POINTS.
- `case_solver.jl`: CLI 솔버 `flow3d`와 자동 설정 (`grid.cell_size`, `grid.dims`, `time.scheme`, `time.cfl`, `time.end_time`, `time.steady_tolerance`, `time.initial`), 격자 차례 풀기 (`initial_field`).
- `examples/flow3d/dfg_3d_1z.toml`, `bin/nuri.jl`에 `using NuriFlow3D`.
- 벤치마크: `benchmarks/bench_flow3d.jl` (빠름), `benchmarks/long_flow3d_{cavity,sphere,dfg}.jl` (오래 걸림, `run.jl`에 들지 않음).
- OpenFOAM 기준 계산: `benchmarks/openfoam/cavity3d.sh` (icoFoam), `sphere.sh` (snappyHexMesh + simpleFoam), `extract_cavity3d.jl`, `read_openfoam.jl`. 결과 `benchmarks/data/flow3d/*.csv`.

## 테스트 결과

환경: 클라우드 conda-forge Julia 1.13.4 (`-t 2`~`-t 4`), OpenFOAM 2412 (conda-forge, MPI 없음), CPU 4개.

- 단위 시험 `packages/NuriFlow3D/test/runtests.jl`: 41/41 통과 (20초).
- 압력 풀이기 제조해 (단위 시험): 격자 8³, 16³, 32³에서 관측 차수 > 1.9.
- Kovasznay Re 40 (`bench_flow3d.jl`): QUICK, 최대 오차 0.0642 → 0.0193 → 0.0050, 관측 차수 1.73, 1.95. 통과 (37초). 중심 차분은 1.84, 2.00.
- 3D 뚜껑 공동 (`long_flow3d_cavity.jl`, OpenFOAM icoFoam 같은 격자, 중심 보간):

| Re | 격자 | 중심선 | 최대 차이 / U | Nuri 최소 | OpenFOAM 최소 |
|---|---|---|---|---|---|
| 100 | 64³ | u_x(z) | 0.0004 | −0.2143 | −0.2141 |
| 100 | 64³ | u_z(x) | 0.0004 | −0.2483 | −0.2482 |
| 1000 | 32³ | u_x(z) | 0.0028 | −0.2261 | −0.2265 |
| 1000 | 32³ | u_z(x) | 0.0045 | −0.3639 | −0.3639 |

- 구 Re 100 (`long_flow3d_sphere.jl`, OpenFOAM 같은 영역 C_D = 1.1023, 문헌 무한 영역 1.087):

| D/h | 칸 수 | C_D 검사 체적 (보고값) | C_D 표면 적분 | OpenFOAM과 차이 | 계산 시간 (`-t 1`) |
|---|---|---|---|---|---|
| 8 | 128×64×64 | 1.2086 | 1.0054 | +9.7% | 16분 |
| 12 | 192×96×96 | 1.1313 | 1.0565 | +2.6% | 78분 |

판정 (가장 가는 격자 3% 안): 통과. 두 방법은 격자를 줄이면 양쪽에서 기준값으로 다가간다.

- DFG 3D-1Z (`long_flow3d_dfg.jl`, 기준 c_D 6.05–6.25, 최선 6.18533; Δp 0.165–0.175, 최선 0.17121):

격자 차례 풀기 (거친 격자 해를 다음 격자의 시작값으로), `-t 2`:

| H/h | D/h | 칸 수 | c_D 검사 체적 (보고값) | c_D 표면 적분 | c_L | Δp (Pa) | 시간 |
|---|---|---|---|---|---|---|---|
| 32 | 7.8 | 196 608 | 6.1953 | 5.8742 | 0.0743 | 0.16477 | 8분 |
| 48 | 11.7 | 681 984 | 6.1044 | 6.0094 | −0.0052 | 0.16714 | 23분 |
| 64 | 15.6 | 1 605 632 | 6.0602 | 6.0968 | −0.0031 | 0.16581 | 58분 |

가장 가는 격자: c_D는 최선값보다 2.0% 낮고, Δp는 3.2% 낮다. 판정 범위 (c_D 6.05–6.25, Δp 0.165–0.175, |c_L| < 0.05) 안이므로 통과 (6/6). 다만 Δp는 범위 아래 끝에 가깝다.

2D 확인 (같은 코드를 z 방향 칸 2개로, DFG 2D-1 Re 20, 기준 c_D 5.5795, Δp 0.11752): D/7.8에서 c_D 5.6189 (+0.7%), Δp 0.11404. D/15.6에서 c_D 5.5730 (−0.1%), 표면 적분 5.5970, Δp 0.11541 (−1.8%).

## 명세와 다른 점

- 힘 보고값의 기본을 표면 적분에서 검사 체적 운동량 수지로 바꿨다. 같은 격자에서 기준값에 더 가깝고 (2D DFG D/7.8: 검사 체적 +0.7%, 표면 −3.0%), 상자 크기에 0.7% 안으로 무관하다. 표면 적분은 `report.force_method = "surface"`로 고를 수 있다. 명세 문서도 고쳤다.
- 3D 공동 Re 1000은 64³ 대신 32³로 비교했다. 클라우드 OpenFOAM이 한 프로세스로만 돌기 때문이다.
- OpenFOAM 공동 기준은 simpleFoam 대신 icoFoam이다 (아래 문제 표).

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| Kovasznay 시험이 몇 시간 걸림 | 작은 영역에서 확산 시간 간격 한계 (ν dt/h² ≤ 1/6)와 느린 정상 도달 | 정확해에서 시작 (정상 해는 시작값과 무관), 얇은 방향은 거친 층에서 묶지 않음 | 해결 |
| 정상 판정이 끝나지 않음 | 한 단계 변화로 판정하면 압력 풀이 허용 오차의 잡음이 시간 미분으로 보임 | 20단계 간격의 변화로 판정 | 해결 |
| 경계 처리가 한 단계 시간의 절반을 씀 | 경계 번호 범위를 배열로 만들어 타입이 불안정 | 튜플로 만들어 타입 고정 | 해결 |
| 3D 공동에서 OpenFOAM과 6% 다름 | OpenFOAM simpleFoam (SIMPLEC, bounded Gauss linear) 해가 y 대칭이 아님 (대칭 위치 칸 속도 3% 차이). 2D와 Nuri는 대칭 | OpenFOAM 기준을 icoFoam으로 바꿈. 32³과 64³에서 Nuri와 0.1% 안 | 해결 |
| 원기둥을 칸 0.4개만 옮겨도 항력이 크게 바뀜, 구 검사 체적 항력이 칸 위치에 따라 14% 흔들림 | BDIM 1차 모멘트 커널 κ₁의 한 항을 2π 대신 2π²로 나눔 | 커널 φ = (1 + cos πt)/2의 1차 모멘트를 직접 적분해 식을 다시 유도, 수치 적분 단위 시험 추가. 흔들림 1%로 줄어듦 | 해결 |
| 표면 적분 양력이 압력 기준값에 좌우됨 | 이산 합 Σ δ n h³이 정확히 0이 아님 | 표면 평균 압력을 빼고 적분 | 해결 |
| 클라우드 OpenFOAM 병렬 실행 안 됨 | conda-forge 빌드는 MPI 없음 (dummy Pstream) | 한 프로세스로 실행, Re 1000 공동은 32³로 비교 | 받아들임 |
| 몸이 실제보다 두껍게 작용 (2D DFG D/7.8 c_D +16%, Δp +7%) | 보정 단계에서 BDIM을 두 번 걸어 전이 구역에서 μ₀가 제곱됨 | WaterLily 순서 u = ½(u* + B(u⁰ + dt·r(u*)))로 바꿈. c_D +0.7%로 줄어듦. 몸이 없는 공동 결과는 영향 없음 | 해결 |
| BDIM 힘 정확도: 표면 적분은 낮게, 검사 체적은 높게 나오고 격자를 줄이면 서로 다가감 | 매끄러운 경계 (폭 2h)의 힘 오차가 칸 크기에 대해 1차에 가까움 | 보정 단계 이중 BDIM을 고친 뒤 차이가 줄어 기본을 검사 체적으로 정함. 구 D/12 +2.6%, DFG 3D H/64 −2.0% | 해결 |

## 질문

없음. 다음 후보: 옥트리 세분화 위 유동 (몸 근처만 가는 칸, 구 D/16 이상을 같은 시간에), 움직이는 몸, Re 100 비정상 와류 (DFG 3D-2Z).
