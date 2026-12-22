# 501j 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_fluid_systems/tl_pipe.jl`: `FluidsPipeTL`에 friction (:haaland, :nominal, :tabulated),
  local_resistance (:equivalent_length, :loss_coefficient), elevation_gain_m, gravity_m_s2 추가.
  기본 선택지면 분할은 Foundation `PipeTL` 그대로, 아니면 새 분할 `FluidsPipeSegmentTL` (PipeTL을 감싸고 손실·높이 항만 바꿈).
- `FluidsPipeSegmentTL`의 Newton 걸음 제한: 포트 유량의 새 |ṁ|을 max(2|ṁ|, ṁ_c)로 자른다 (ṁ_c = Re_tur S μ/D_h).
- 단위 시험 `packages/NuriNetwork/test/lib_fluid_systems/tl_pipes.jl` "501j" 37개: 매개변수, 기본 선택지 = PipeTL (관성 있음·없음),
  손실 식·높이 항·에너지 항, 차분 야코비안 (3 선택지 × 3 유량), 시험 모델 대 기준해.
- 벤치마크 `benchmarks/lib_fluid_systems/tl_pipe_options_fixtures.jl`, `bench_tl_pipe_options.jl` (J1, J2, J3, 27개).
- MATLAB `benchmarks/matlab/simscape_lib_fluid_systems_tl_pipe_options.m` (PC 큐).

## 테스트 결과

준정상 기준해와의 상대 오차 (t > 0), 모든 풀이기·rtol: J1 3.3e-4, J2 3.0e-4, J3 2.5e-4. 한계 2e-3, 2e-3, 1e-3.
오차가 rtol과 상관없이 같다. 준정상 기준해가 관 체적실 압축성 (ρV/β ṗ ≈ 1e-3 ṁ)을 빼기 때문이다.
Simscape 기록 (R2026a, ode15s rtol 1e-10)과의 차이, rtol 1e-10: J1 2.1e-8, J2 2.5e-10 (DOPRI5 1.9e-9), J3 3.2e-8. 한계 2e-7.
PC가 추정 4가지를 모두 확인했다 (에너지 높이 일 항은 simlog 에너지 수지로 따로 확인, 잔차 비 1.00000).
J1, J3은 Simscape 풀이 중 최소 걸음 경고가 나왔지만 기록은 끝까지 나왔다.

## 명세와 다른 점

없음. 문서에 없는 부분은 `docs/tasks/501j-tl-pipe-options.md`의 추정 4가지다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 기준해 차이 1.4e-2 | 섞인 공기 0.5%가 관 용량을 키워 유량이 늦게 따라감 | 시험 모델 물의 섞인 공기를 0으로 | 해결 |
| J3 BDF rtol 1e-6에서 회로망 Newton 발산 (t = 0.40) | 표 마찰과 전이 혼합의 꺾인 기울기 사이를 큰 걸음이 오감 | 분할 포트 유량 걸음 제한 | 해결 |
| Simscape 관 안 경계 압력 | 포트가 아니라 simlog에서 읽어야 함 | simlog segment(1).B.p (PC가 찾음) | 해결 |

## 질문

없음.
