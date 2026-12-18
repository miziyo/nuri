# 305a 문제 기록

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| Band-Limited Op-Amp 열린 루프 (A2: A 10, f 1 kHz, V̇ 5000 V/s, 입력 sin(2000π t))를 `simulate`의 DOPRI5와 NDF (rtol 1e-10, n_steps 300)로 풀면 t ≈ 0.62 ms부터 출력이 어긋나 최대 오차 4.3 V | 미확인 | A2 벤치마크는 BDF만 잰다 | 결정 대기 |

재현: `benchmarks/lib_electrical/integrated_circuits_fixtures.jl`의 `ic_case_system("A2")`를 DOPRI5 (rtol 1e-10, atol 1e-12)로
`simulate(...; t_end=3e-3, n_steps=300)`.

관찰:
- 같은 상태 식 dx/dt = clamp(2π f (A sin(2000π t) − x), ±V̇)를 NuriODE `solve_ode` DOPRI5로 한 번에 풀면 끝 값이 맞다.
- 회로망에서 어긋난 구간의 x 기울기가 −5200, −7800, −10350 V/s로 커진다 (자르기 한도 5000을 넘는다).
- DOPRI5와 NDF가 같은 틀린 값 (차이 1e-8)을 내고, BDF와 기준해는 3.6e-10으로 맞는다. n_steps 3000이면 오차 2e-8.
- 원천을 블록 입력 (ControlledVoltageSource) 대신 시간 파형 원천 (WaveformVoltageSource)으로 바꿔도, `is_linear`,
  `has_state_dependent_coefficients`를 바꿔도 같다.

짐작: 조밀 기록 (`record_dense_outputs!`)에서 걸음 안 시각에 회로망을 평가할 때 풀이기 내부 값 (예: FSAL 미분)이나
회로망 캐시가 바뀌는 경우. 작업 폴더 밖 코드라 이 스레드에서 고치지 않는다.
