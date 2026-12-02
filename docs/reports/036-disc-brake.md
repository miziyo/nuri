# 036 보고서

## 구현한 것

| 파일 | 설명 |
|---|---|
| `packages/NuriNetwork/src/disc_brake.jl` | `DiscBrake` (회전 포트 하나, 압력 입력 P [Pa]). Stribeck 토크와 Jacobian을 도우미 `disc_brake_torque_and_slope`로 계산한다. 검사와 docstring 포함. `friction.jl`은 바꾸지 않았다. |
| `packages/NuriNetwork/src/NuriNetwork.jl` | `include("disc_brake.jl")`과 `DiscBrake` export 추가. |
| `packages/NuriNetwork/src/network_case.jl` | CLI 타입 `disc_brake` (`r_mean`, `bore`, `n_pads`, `mu_static`, `mu_coulomb`, `brkwy_vel`, `visc_coef`, 모두 SI). |
| `examples/system/disc_brake.toml` | 모델 R2 (`sine_wave` 둘 → `physical_network`, dopri5, rtol 1e-8, atol 1e-11, t_end 6, n_steps 100). |
| `benchmarks/disc_brake_fixtures.jl` | R1, R2 모델 (시제품 `build`와 같은 부품 순서와 이름), 출력 행 선택 `[1,2]`, `[1,3]`, 기준·Simscape CSV 읽기, 상대 오차. |
| `benchmarks/bench_disc_brake.jl` | B1~B3 (`DISC_BRAKE` 줄). 한계는 명세 표 그대로다. |
| `benchmarks/compare/disc_brake_work_precision.jl` | R1, R2 × dopri5 m = 4, 6, ..., 48, bdf·ndf m = 4, 6, ..., 46 (모델당 67줄, 모두 134줄). 세 방법 모두 `auto_scale_absolute_tolerance=true`. |
| `benchmarks/compare/alternating_timing.jl` | `MEASUREMENTS`에 `"disc_brake"` (MATLAB `simscape_disc_brake_timing`, 쌍 셋, 보고만 할 쌍 없음)와 사용법 주석의 이름 목록. |
| `benchmarks/bench_system_speed.jl` | 별도 난수열 이름 목록에 `"disc_brake"` 추가. |
| `packages/NuriNetwork/test/disc_brake.jl`, `runtests.jl` | 단위 테스트 1~7 (`runtests.jl`에 `include` 추가). |
| `docs/reports/036-disc-brake.md` | 이 보고서. |

구현 내용: 법칙은 명세와 같다. 필드는 `pressure_torque_m3` (A R_m N [m³]), `static_coefficient`, `kinetic_coefficient`, `breakaway_velocity_rad_s`, `viscous_N_m_s_rad`다. 시제품과 곱셈·덧셈 순서를 같게 두었다 (`pi * D_b^2 / 4 * R_m * N`, `√(2e) (μ_s − μ_k) P⁺ A R_m N`, 토크 합의 순서). 이 순서가 시제품 측정값(B1 한계의 근거)과 비트 단위로 같게 한다.

## 테스트 결과

**테스트를 실행하지 못했다.** 이 세션에는 파일 읽기·쓰기 도구만 있고 Julia, MATLAB, 셸 명령을 실행할 수 없었다. 단위 테스트, 벤치마크, 관측 수렴 차수와 CSV 생성은 모두 확인하지 못했다. 검수 에이전트가 아래를 실행해야 한다.

```
julia --project=. -e "using Pkg; Pkg.test()"
julia --project=. benchmarks/run.jl
julia --project=. benchmarks/compare/disc_brake_work_precision.jl <결과.csv>
```

코드를 읽어서만 확인한 것:

- 정적 토크 시험 1의 값: ω = 0.05, P = 1e6, 기본값에서 Stribeck 항 3.43 + 쿨롱 항 16.49 = 19.92 N·m로 명세의 19.920106658833546과 맞는다 (손 계산, 유효숫자 3자리).
- `test/cleanup.jl`의 금지 표기(조건식 `!` 괄호 묶음, 논리값 `==` 비교)가 새 파일에 없고, 새 파일은 모두 `#`로 시작하며 docstring 첫 줄이 4칸 들여쓰기 서명이다.
- 기존 벤치마크 줄과 CLI 출력: 기존 파일은 `bench_system_speed.jl`의 이름 목록 한 단어, `alternating_timing.jl`의 항목, `NuriNetwork.jl`·`network_case.jl`의 한 줄 추가뿐이다. 기존 부품과 `friction.jl`은 바꾸지 않았다. 예제 이름 `disc_brake`를 별도 난수열 목록에 넣었으므로, 파일 이름 순서에서 `disc_brake.toml`보다 뒤에 오는 기존 전기 예제의 표본이 바뀌지 않는다.

## 명세와 다른 점

없음.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 테스트와 벤치마크를 실행하지 못했다 | 이 세션에서 Julia, MATLAB, 셸 실행이 불가능했다 | 기존 코드(`drum_brakes.jl`, `brake_fixtures.jl`, `bench_brake.jl`, `brake_work_precision.jl`, 033 테스트)의 패턴을 그대로 따라 썼다 | 결정 대기 (검수 에이전트가 실행) |
| 예제 `disc_brake.toml`이 기존 검사 세 개(`system_speed.jl` "희소와 밀집 BDF 끝 값", `sparse_network.jl` 예제 반복, `bench_system_speed.jl` 구조 검사)에 들어가는데 통과를 확인하지 못했다 | 이 검사들이 `examples/system`의 모든 예제를 돈다 | 허용치는 바꾸지 않았다. 명세의 시제품 측정(R2 BDF 차이 0, DOPRI5 상대 2.3e-14)에 기댄다 | 결정 대기 |
| 단위 테스트 3이 033의 `static_brake_torque`(drum_brakes.jl)를 다시 쓴다 | 같은 배치의 도우미를 중복해서 정의하지 않으려 했다 | `runtests.jl`에서 `drum_brakes.jl` 뒤에 `disc_brake.jl`을 `include`한다. 이 파일만 따로 실행하면 정의가 없다 | 받아들임 |
| 단위 테스트 5의 `RotationalFriction` 치환 모델을 테스트 파일 안에서 따로 만들었다 | 명세가 b − 기준 연결과 상수 P = 2e5 모델을 요구하지만 공용 fixture에는 없다 | 테스트 파일에 `constant_pressure_r2_system(use_friction, pressure_Pa)`를 두었다. 마찰의 두 토크는 `μ P (π D_b²/4) R_m N` 순서로 계산해 부품의 곱셈 순서와 다를 수 있으나 명세가 반올림 수준 차이를 허용한다 | 받아들임 |

## 질문

없음
