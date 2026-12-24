# 313b 보고서: Rotating Air Gap, Magnetic Rotor

## 구현한 것
- `packages/NuriNetwork/src/lib_electrical/rotating_air_gap.jl`:
  - `RotatingAirGap` (포트 R, C, N, S): 표면 자석 회전자와 고정자 치 하나 사이의 공극. 식은 PC 측정
    `docs/problems/312z-pc-probe.md` 6절이다. A = 2π r l/N_s, P = μ₀A/(g + l_m/μ_r) (각도 무관),
    Φ = B₀A(l_m/μ_r)/(g + l_m/μ_r)·sinβ/β (β = N_rπ/N_s), α = N_r(θ − (n − 1)2π/N_s),
    φ = P F − Φ cos α, T = N_r Φ F sin α + N_r Φ²(μ_r g/l_m)/(2P) sin 2α.
  - 상태는 상대각 θ 하나다 (dθ/dt = ω_C − ω_R, 처음 값 `initial_angle_rad`). 내부 미지수는 없다.
    자속은 N → S, 토크 T는 C 축을 θ가 커지는 쪽으로 민다 (C 포트에 흐름 −T, R 포트에 +T).
  - `MagneticRotor` (포트 R, C, N₁…N_{N_s}, S₁…S_{N_s}): 치 n = 1…N_s의 공극을 한 축에 단 것 (7절).
    각도 상태 하나를 모든 치가 나눠 쓴다. `port_domains`는 N_s에 맞춰 2 + 2N_s개다.
  - 공통 도움: `AirGapGeometry`, `air_gap_geometry` (P, Φ, 코깅 계수), `air_gap_tooth` (φ, T, ∂T/∂F),
    `air_gap_coenergy` (W' = P F²/2 − Φ F cos α − (K_c/2N_r) cos 2α).
  - `instrumented=true`면 출력: Rotating Air Gap (F, φ, T, θ [deg]), Magnetic Rotor (F_n, φ_n, T_n 반복, θ [deg]).
    Simscape simlog 열 (mmf, phi, t, rotorAngle)과 같은 순서다.
- 케이스 키: `rotating_air_gap`, `magnetic_rotor` (`case_registry_313b.jl`). 키는 Julia 키워드 이름이다.
- 시험 회로 `benchmarks/lib_electrical/air_gap_fixtures.jl`, 벤치마크 `bench_air_gap.jl` (Simscape 5사례).
- 단위 시험 `packages/NuriNetwork/test/lib_electrical/rotating_air_gap.jl`.
- `docs/simscape-inventory.csv` 두 행의 benchmark 칸.

## 테스트 결과
`julia --project=. benchmarks/lib_electrical/bench_air_gap.jl` (BDF rtol 1e-9, atol 1e-11): 44개 통과.
판정 한계: 자속 1e-14 Wb, 토크 1e-10 N·m, 각 1e-9도, 기자력 1e-9 A (기록은 열두 자리로 적혀 있다).

| 사례 | 자속 [Wb] | 토크 [N·m] | 각 [deg] | 기자력 [A] |
|---|---|---|---|---|
| mg_gap0 (F = 0) | 6.3e-16 | 5.5e-13 | 5.7e-14 | 0 |
| mg_gap1000 (F = 1000 A) | 5.3e-16 | 5.1e-12 | 5.7e-14 | 0 |
| mg_slot3 (치 3) | 5.7e-16 | 5.0e-12 | 5.7e-14 | 0 |
| mg_other (N_r 4, N_s 6, 다른 치수) | 5.2e-16 | 7.4e-13 | 5.7e-14 | 0 |
| mg_rotor (Magnetic Rotor, 치마다 자기 저항, 27열 최대) | 6.8e-16 | 6.8e-13 | 5.7e-14 | 6.4e-11 |

단위 시험 (`julia --project=. <드라이버> packages/NuriNetwork/test/lib_electrical/rotating_air_gap.jl`): 88개 통과.
- 매개변수 검사, 기본 Φ가 mg_gap0의 t = 0 자속 (−4.23223166584e-4 Wb)과 1e-10 안에서 같음.
- 야코비안과 앞쪽 차분 비교 (Rotating Air Gap 세 각, Magnetic Rotor N_s = 6).
- 토크·자속과 공동 에너지의 일관성: T = ∂W'/∂θ, φ = ∂W'/∂F (중심 차분, 두 매개변수 묶음, 세 점).
- 자유 관성 (C 축, J 1e-3 kg·m², 처음 5 rad/s, F 500 A): ½Jω² − W'(θ, F)가 0.5 s 동안 1e-6 J 안에서 보존된다.
  속도는 1 rad/s 넘게 바뀐다. 토크 부호가 틀리면 이 시험이 실패한다.
- Magnetic Rotor의 잔차·야코비안이 치마다 Rotating Air Gap 9개를 단 것과 같음, F = 0에서 코깅 토크의 합이 0.
- Simscape 기록 4사례 (mg_gap1000, mg_slot3, mg_other, mg_rotor)와 mg_rotor 토크 합 ≤ 1e-10 N·m.
- 케이스 키 (`lane_component_from_params`) 두 개.

정리 규칙 시험 (`test/cleanup.jl`): 16388개 통과.

## 명세와 다른 점
- **θ의 부호**: 작업 지시는 dθ/dt = ω_R − ω_C였지만 측정 스크립트에서 L1 (R)은 고정 축, L2 (C)가 +2π rad/s로 도는 축이고
  기록의 rotorAngle은 커진다. 측정 문서의 "θ는 L2 축에서 L1 축을 뺀 각"과 같게 dθ/dt = ω_C − ω_R로 두었다.
  포트 순서는 Simscape와 같다 (R, C, N, S). 토크는 측정 문서대로 C (L2) 축을 θ가 커지는 쪽으로 민다.
- 고장 (자석 감자) 기능은 없다 (PC 측정에서도 재지 않았다, 8절).
- Magnetic Rotor의 배열 자기 포트는 치마다 스칼라 포트 두 개 (N_n, S_n)로 나누었다. 포트 순서는 N₁…N_{N_s}, S₁…S_{N_s}다.

## 겪은 문제
| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 지시의 dθ/dt = ω_R − ω_C가 기록과 반대 방향 | 측정 회로에서 도는 축이 L2 (C) 포트다 | 스크립트 연결과 기록으로 dθ/dt = ω_C − ω_R를 확인했다 | 해결 |

## 질문
- Simscape 포트 이름 L1 = "회전자 R", L2 = "고정자 C"는 PC 측정 문서를 따랐다. 실제 블록에서 L1이 고정자 (C)라면
  Nuri 포트 이름만 바뀐다 (식과 연결 순서는 그대로다). 블록 창에서 포트 이름을 한 번 확인해 주면 좋겠다.
