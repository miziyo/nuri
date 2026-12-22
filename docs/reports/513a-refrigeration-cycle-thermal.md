# 513a 고정 압력 냉동사이클의 독립 과도 해석

## 구현한 것

정격 조건과 외부 열원 온도, 속도비를 지정하면 Nuri가 냉매와 기체의 14개 상태를 적분한다. [이전 압축기 대조](513a-refrigeration-cycle.md)의 측정 압력·흡입 엔탈피를 사용하지 않는다. [공개 열교환기 식](https://www.mathworks.com/help/hydro/ref/systemlevelcondenserevaporator2pg.html)의 3구간 전열과 [냉동사이클 구성](https://www.mathworks.com/help/hydro/ref/systemlevelrefrigerationcycle2p.html)을 참고했다.

- [구현](../../packages/NuriNetwork/src/lib_fluid_systems/refrigeration_cycle_thermal.jl)은 정격 열량에서 향류 열교환기 전열 계수를 역산한다. 액체·혼합물·증기 영역의 막전도도를 엔탈피 구간에 따라 합성하고 혼합물에는 건도 구간 평균을 적용한다. Simscape 출력으로 계수를 맞추지 않았다.
- 열교환기마다 냉매 유입부와 3개 구간의 비엔탈피, 기체 3개 구간의 온도를 둔다. 냉매 구간의 식은 M dh/dt = ṁ(h상류 − h) − Q, 기체 식은 C dT/dt = ṁg cp (T상류 − T) + Q다. 응축기 출구 엔탈피를 팽창 후에도 유지하며 증발기 출구에서 다음 압축기 상태를 구한다.
- [명령줄 예제](../../examples/lib_fluid_systems/refrigeration_cycle_thermal.toml)와 Julia의 `NuriNetwork.ThermalRefrigerationCycle2P`를 함께 지원한다. 출력 1~4는 냉매 방열·흡열량 [W], 축동력 [W], 냉매 유량 [kg/s]이다. 5~6은 외부 난방·냉방 열량 [W]이다. 두 쌍의 차이는 기체 축열에 반영한다.
- [단위 시험](../../packages/NuriNetwork/test/lib_fluid_systems/refrigeration_cycle_thermal.jl)은 기존 513a 시험에서 읽는다. [벤치마크](../../benchmarks/lib_fluid_systems/bench_refrigeration_cycle_thermal.jl)는 전체 벤치마크의 파일 자동 검색 대상이다. [MATLAB 스크립트](../../benchmarks/matlab/simscape_lib_fluid_systems_refrigeration_cycle.m)는 세 번째 인수로 `'speed'`를 받으면 새 6개 회로를 실행한다.

## 테스트 결과

Julia 1.13.3, `-O0 --startup-file=no`, MATLAB R2026a를 사용했다. 기존 513a 판정과 기준 자료는 유지했다.

| 확인 범위 | 결과 |
|---|---|
| 추가 단위 시험 | 116/116 통과. 기존 정격·순간 압축기 포함 316/316 |
| 추가 벤치마크 | 158건 통과, 4개 신호군 미달 |
| 조밀·희소 풀이 | 11개 운전점에서 전체 출력 절대차 10⁻¹⁰ 미만 |
| 정지·반속·125% Simscape 실측 | 1번·5번 각 3개, 두 번 생성한 6개 CSV의 SHA-256 일치 |
| 속도비 1인 1번 CLI | 1 ms에서 Qc 131.596211 W, Qe 100.048756 W, Pwr 33.541548 W |

### 조건별 결과

각 신호의 101개 시점에서 최대 절대차를 기준 신호의 최대 크기로 나눴다. 표에서 수치가 있는 40건은 모두 10⁻⁷을 넘었다. ‘영 통과’는 정지 시의 영 신호가 절대차 10⁻¹⁰ 미만인 4건이다. 전체 회귀에서는 각 신호의 운전점별 최대 상대 오차를 하나로 모아 네 건의 `@test_broken`으로 판정하고, 영 신호는 따로 검사한다. 정지하지 않은 9조건에서 초기 축동력·유량만은 모두 10⁻⁷ 이내였다. 전체 시계열은 미달이다.

표의 파일은 `benchmarks/data/simscape_lib_fluid_systems_refrigeration_` 뒤에 파일명과 `.csv`를 붙인다.

| 파일 | 속도비 | Qc | Qe | Pwr | ṁ |
|---|---:|---:|---:|---:|---:|
| trace_01_3 | 1 | 2.139e-4 | 1.407e-4 | 4.511e-6 | 2.021e-7 |
| trace_02_3 | 1 | 2.108e-5 | 1.483e-4 | 5.841e-6 | 2.757e-7 |
| trace_03_3 | 1 | 5.025e-5 | 1.443e-4 | 5.434e-6 | 1.071e-6 |
| trace_04_3 | 1 | 3.974e-5 | 1.152e-4 | 3.427e-6 | 1.800e-6 |
| trace_05_3 | 1 | 1.671e-4 | 1.262e-4 | 5.646e-6 | 1.951e-6 |
| cycle_speed_01_050 | 0.5 | 3.244e-3 | 2.395e-3 | 4.285e-5 | 1.509e-4 |
| cycle_speed_01_125 | 1.25 | 5.593e-4 | 9.502e-4 | 1.718e-5 | 8.832e-5 |
| cycle_speed_01_000 | 0 | 9.120e-3 | 3.479e-3 | 영 통과 | 영 통과 |
| cycle_speed_05_050 | 0.5 | 2.702e-3 | 1.238e-3 | 6.108e-5 | 1.102e-4 |
| cycle_speed_05_125 | 1.25 | 4.777e-4 | 5.155e-4 | 2.453e-5 | 6.827e-5 |
| cycle_speed_05_000 | 0 | 7.870e-3 | 2.306e-3 | 영 통과 | 영 통과 |

MATLAB에서 `addpath('benchmarks/matlab')` 후 `simscape_lib_fluid_systems_refrigeration_cycle([], [1 5], 'speed')`로 새 CSV를 재현한다. 원래 모드와 속도 변경 모드 모두 ode23t, 최대 간격 2.5 μs인 자료를 비교했다. 여기서 속도비는 각 시험 내내 일정하다.

```powershell
& $julia -O0 --startup-file=no -e 'using Test, NuriNetwork; include("packages/NuriNetwork/test/lib_fluid_systems/refrigeration_cycle.jl")'
& $julia -O0 --startup-file=no benchmarks/lib_fluid_systems/bench_refrigeration_cycle_thermal.jl
& $julia -O0 --startup-file=no bin/nuri.jl run examples/lib_fluid_systems/refrigeration_cycle_thermal.toml
```

이 PC의 `local/513a/continue/compare.jl`은 44개 비교별 최대 오차 시각과 두 값을 `comparison.csv`에 저장한다. 같은 위치의 `rk_check.jl`에서 1번 반속 0.5초를 고정 간격 RK4로 8·16·32·64·128분할했다. 방열량 관측 차수는 −0.706, 1.258, 2.932, 흡열량은 4.092, 4.286, 4.889였다. 방열량의 간격 차이가 단조롭게 감소하지 않아 네 차수 수렴을 확인하지 못했다.

## 명세와 다른 점

두 냉매 압력과 상별 보유 질량을 정격값으로 고정했다. 기체는 100825 Pa에서 cp=1000 J/(kg·K), R=287 J/(kg·K)인 이상기체의 고정 열용량으로 근사한다. 기체 입구는 온도 포트이며 기체 압력망은 풀지 않는다. 수액기 및 팽창밸브의 유량 지연은 생략한다. 0~1 ms에서 확인한 유효범위를 장기 운전이나 상 소실에 그대로 적용할 수 없다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 정격 초기 구간별 열량 분배 반복 불안정 | 상 경계에서 전열계수가 급변한다. | 완화율 0.2로 연립 조건을 반복하고 수렴 실패 시 오류를 내도록 했다. | 해결 |
| 응축·증발 열량의 초기 오차 | 정격 열량은 맞아도 상별 막전도도와 구간 면적 분배의 기준 구현과 차이가 남는다. | 실측 재입력이나 계수 맞춤 없이 11조건 각각의 차이를 보존했다. | 결정 대기 |
| 축동력과 유량의 시간 변화 차이 | 고정 압력 모델에는 기준 회로의 압력 과도 변화가 없다. | 초기 일치와 시계열 미달을 분리했다. 수액기·밸브·압력 연성이 후속 과제다. | 결정 대기 |

## 질문

없음
