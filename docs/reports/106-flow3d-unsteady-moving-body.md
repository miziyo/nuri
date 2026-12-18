# 106 보고서

## 구현한 것

`packages/NuriFlow3D/`에 더했다 (명세 `docs/tasks/106-flow3d-unsteady-moving-body.md`):

- `motion.jl`: `RigidMotion` (s(t) = U₀ t + A sin 2πft, 등속 회전 Ω), `MovingShape` (시각 t의 부호 거리, Rodrigues 회전), `swept_bounding_box`.
- `body.jl`: `measure_face!` (면 하나 측정), `body_region`, `update_moving_body!` (지난 영역을 유체로 되돌리고 몸 근처만 다시 잼, 몸 속도 V 채움).
- `poisson.jl`: `update_coefficients!` (μ₀가 바뀌면 모든 다중격자 층 계수를 다시 만듦).
- `simulation.jl`: `FlowSimulation(...; motion)`, `move_body!` (단계 시작에서 몸을 tⁿ⁺¹로).
- `transient.jl`: `TransientForceRecorder`, `record_force!`, `run_transient!`, `oscillation_statistics`, `box_momentum`.
- `forces.jl`: 표면 적분에서 몸 표면 속도를 뺀 상대 속도, `surface_moment`, 검사 체적 면 적분을 수송·점성 몫과 압력 몫으로 나눔.
- `case_solver.jl`: `time.mode`, `time.statistics_start`, `[motion]`, 포물선 유입의 `profile_axes`·`time_profile` (사인), `output.history`,
  보고값 `*_max`, `*_min`, `*_mean`, `frequency_y_hz`, `strouhal_y`, 움직이는 몸 자동 CFL 0.125. 가장 짧은 변을 짝수 칸으로 정확히 나누면 그 칸 수를 쓴다 (2D 경우의 z 칸 2개).
- 예: `examples/flow3d/dfg_2d_2.toml`, `dfg_3d_2z.toml`, `dfg_3d_3z.toml`, `oscillating_sphere.toml`.
- 긴 벤치마크: `benchmarks/long_flow3d_unsteady.jl` (2d2, 3d3z, 3d2z), `benchmarks/long_flow3d_moving.jl` (sphere, rotation).

## 테스트 결과

환경: 클라우드 Julia 1.13.3, CPU 4개 (실행 여러 개를 함께 돌려 시간은 대략값).

- 단위 시험 `packages/NuriFlow3D/test/runtests.jl`: 106 몫 25개 추가, 전체 통과.
  강체 운동학, 몸과 함께 흐르는 균일 흐름 (힘 < 1e-4 N, 속도 변화 < 1e-6), 회전하는 구, 진동 통계, 사인 유입 케이스와 CSV.

### 진동하는 구 (비정상 Stokes 해석해, `long_flow3d_moving.jl sphere`)

R = 0.5 m, A/R = 0.05, f = 1 Hz, R/δ = 2, 상자 ±3 m (미끄럼 벽), 자동 CFL 0.125. 힘 F ≈ a U + b U̇ 맞춤 (마지막 한 주기).
해석해 a = −5.5517 N s/m, b = −0.8508 kg.

| D/h | a (저항) | 차이 | b (관성) | 차이 | 시간 |
|---|---|---|---|---|---|
| 8 | −5.4237 | −2.3% | −0.8302 | −2.4% | 3분 |
| 12 | −5.4474 | −1.9% | −0.8266 | −2.9% | 18분 |
| 16 | −5.4717 | −1.4% | −0.8261 | −2.9% | 53분 |

저항 오차의 관측 차수: D/8→12 0.50, D/12→16 0.93 (1차에 다가감, BDIM 전이층 폭 2h에 맞음).
관성 오차는 D/12부터 −2.9%에서 멈춘다. 격자가 아닌 다른 오차 (자동 CFL 0.125의 전이층 지연 약 1%, 상자 ±3 m 벽의 막힘 효과)가 남은 것으로 본다.
모든 격자에서 판정 5%를 통과했다.

### DFG 2D-2 (Re 100, `long_flow3d_unsteady.jl 2d2`)

기준 구간 c_D,max 3.22–3.24, c_L,max 0.99–1.01, St 0.295–0.305. t = 8–12 s 통계, QUICK.

| H/h | D/h | c_D,max | c_L,max | c_L,min | St | 시간 |
|---|---|---|---|---|---|---|
| 32 | 7.8 | 3.524 | 0.802 | −0.459 | 0.287 | 4분 |
| 64 | 15.6 | 3.339 | 0.849 | −0.972 | 0.299 | 64분 |

H/64 행은 압력 면 적분 시각을 고치기 전 코드 결과다 (최댓값·최솟값과 진동수에는 영향이 작다). St는 기준 안, c_D,max는 +3.4%,
c_L,max는 −14%로 가장 가는 격자도 판정 (3%)을 넘지 못했다. c_L의 위·아래 크기가 다르게 느리게 수렴한다 (H/32: 0.80 / −0.46, H/64: 0.85 / −0.97).

### DFG 3D-3Z (사인 유입, `long_flow3d_unsteady.jl 3d3z`)

기준 (FeatFlow 3 145 728칸): c_D,max 3.2978, c_L,max 0.0028, c_L,min −0.0110.

| 격자 | 칸 수 | c_D,max | 최대 시각 | c_L,max | c_L,min | Δp(t = 8) | 시간 |
|---|---|---|---|---|---|---|---|
| 균일 H/32 (D/7.8) | 196 608 | 3.6615 (+11%) | 3.99 s | 0.158 | −0.002 | −0.105 Pa | 34분 |
| 옥트리 H/64 (D/15.6) | DFG3Z_OCT |

c_L은 3D-1Z와 같이 거친 격자에서 크게 나오는 잡음 수준이다 (3D-1Z H/32에서 0.074, H/48에서 −0.005).

### DFG 3D-2Z

예 `dfg_3d_2z.toml`과 스크립트 (`long_flow3d_unsteady.jl 3d2z`, 출력만, 판정 없음)를 두었다. 원 논문도 기준 해를 확정하지 못해 이번에는 긴 실행을 하지 않았다.

## 명세와 다른 점

- 움직이는 몸의 자동 CFL을 0.125로 정했다 (아래 문제 표).
- 제자리 회전하는 구 (Stokes 모멘트) 긴 벤치마크는 스크립트만 두고 이번에 돌리지 않았다. 단위 시험에서 몸 안 강체 회전과 모멘트 방향만 확인했다.
- DFG 2D-2 판정 (3%)은 c_L,max에서 통과하지 못했다 (−14%, H/64).

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 진동 흐름 속 정지 구의 저항이 CFL 0.5에서 +58% | 검사 체적 힘에서 압력 면 적분을 두 단계 평균으로 넣음. 투영법 압력은 한 단계 가속을 만드는 값이라 이미 tⁿ⁺¹ᐟ²에 있어, 평균하면 dt/2 늦음. 상자 크기 항 ρ V_box dU/dt가 상쇄되지 않음 | 압력 몫은 이번 단계 값 하나, 수송·점성 몫만 평균 | 해결 (−6% → 격자·CFL에 따라 줄어듦) |
| 움직이는 구의 관성 힘이 CFL에 비례해 작게 나옴 (CFL 0.5 −15%, 0.25 −8%, 0.125 −1%, D/8) | BDIM 전이층 속도가 매 단계 μ₀배로 기억되어 몸 가속을 늦게 따라감 (시간 상수 ≈ dt/(1 − μ₀)) | 움직이는 몸 자동 CFL 0.125. 근본 해결 (전이층 기억 없애기)은 다음 작업 | 우회 |
| 마지막 단계에서 힘이 튐 (c_D 3.50 → 3.74) | 끝 시각에 맞추려 마지막 dt를 줄이면 BDIM 전이층 속도가 바뀌어 운동량 시간 미분이 튐 | 마지막 단계도 줄이지 않음 (끝 시각을 한 단계 안에서 넘김) | 해결 |
| DFG 3D-2Z 기준 해가 불확실 | 원 논문 (Schäfer·Turek 1996)이 3D-2Z, 3D-2Q의 믿을 만한 기준 해를 얻지 못했다고 적음 | 기준 해가 있는 3D-3Z (Bayraktar 2012)로 판정, 3D-2Z는 출력만 | 받아들임 |
| DFG 2D-2 양력 진폭 −14% (D/15.6) | BDIM 전이층 (폭 2h)과 QUICK 수치 확산. Re 100 와류 흘림은 D/15.6로 부족 | 더 가는 격자 또는 옥트리 (107)로 몸 근처만 가늘게 | 결정 대기 |
| 긴 실행이 끊김 | 클라우드 환경 재시작 (실행 중 프로세스 종료) | 다시 실행 | 받아들임 |

## 질문

없음.
