# 513a 냉동사이클의 정격 열부하

## 구현한 것

[System-Level Refrigeration Cycle (2P)](https://www.mathworks.com/help/hydro/ref/systemlevelrefrigerationcycle2p.html)의 냉방 부하와 COP로 지정하는 정격점만 구현했다. 이 PC에 설치된 R2026a의 `system_level_refrigeration_cycle.ssc`에서 축동력과 냉매 동력의 구분을 확인했다.

- `packages/NuriNetwork/src/lib_fluid_systems/refrigeration_cycle.jl`에서 저압 과열 증기와 고압 과냉 액체의 물성으로 h₁, h₃을 산출한다. 스로틀은 h₄=h₃이다. 축동력 P=Qe/COP, 유량 ṁ=Qe/(h₁−h₄), 압축 후 h₂=h₁+ηmP/ṁ, 방열량 Qc=Qe+ηmP로 계산한다. 등엔트로피 효율이 1을 넘는 조건은 거부한다.
- `packages/NuriNetwork/test/lib_fluid_systems/refrigeration_cycle.jl`에서 열 포트 부호, 물성 역산, 에너지 수지, 잘못된 입력을 검사한다.
- `benchmarks/matlab/simscape_lib_fluid_systems_refrigeration_cycle.m`은 기체측 저장조 4개와 물 냉매를 연결한다. 열교환기 정격 초기화의 냉매 비엔탈피와 양쪽 기체 질량 유량·비엔탈피를 `benchmarks/data/simscape_lib_fluid_systems_refrigeration_cycle_01.csv`부터 `05.csv`까지 기록한다.
- `benchmarks/lib_fluid_systems/bench_refrigeration_cycle.jl`에서 독립적으로 기체측 ṁΔh를 구해 두 열량과 동력·냉매 유량을 대조한다. 냉매측 네 비엔탈피도 따로 대조한다.
- `examples/lib_fluid_systems/system_level_refrigeration_cycle_2p.toml`은 열 포트 두 개에 연결한 100 W 냉방 예제다.

## 테스트 결과

MATLAB R2026a에서 `addpath('benchmarks/matlab'); simscape_lib_fluid_systems_refrigeration_cycle()`로 재현한다. 기체측 입구는 293.15 K, 420 K이며 각각 0.1 kg/s다. 물 냉매는 90~105 kPa에서 증발하고 180~250 kPa에서 응축한다. 냉방 부하 60~150 W, 기계 효율 0.9~1, COP 3~5의 조합 5개를 검사했다.

| 시험 | 결과 |
|---|---|
| 정격 부하·열수지·입력 검증 | 170/170 |
| 5개 회로의 밀집·희소 풀이 | 70/70 |
| 정격 열량·축동력·냉매 유량의 최대 상대 오차 | 4.208×10⁻¹³ 미만 |
| 네 비엔탈피의 최대 상대 오차 | 6.051×10⁻¹³ 미만 |
| 명령줄 예제 | 응축 131.666667 W, 증발 100 W, 축동력 33.333333 W, 유량 4.51903609×10⁻⁵ kg/s |

```sh
julia --project=. -e 'using Test, NuriNetwork; include("packages/NuriNetwork/test/lib_fluid_systems/refrigeration_cycle.jl")'
julia --project=. benchmarks/lib_fluid_systems/bench_refrigeration_cycle.jl
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/system_level_refrigeration_cycle_2p.toml
```

실제 실행은 저장소 지침의 Julia 1.13.3, `--startup-file=no`, 패키지별 `JULIA_LOAD_PATH`를 사용했다.

## 명세와 다른 점

계산 대상은 열교환기의 **정격 초기 상태**다. 각 열교환기의 냉매측 입출구 비엔탈피와 기체측 정격 열량을 비교했다. Julia에서 101시점에 걸쳐 이 정격 부하가 일정함을 검사했다. Simscape 비교는 t=0에서 한 번이다.

Simscape의 순간 포트 Qc, Qe, Pwr는 정격량과 다르다. 최고 상대 차이는 각각 0.0613%, 0.0627%, 0.6208%였다. 이 값은 CSV와 검사 로그에 별도로 남겼다. 외부 기체망 동역학, 속도 제어, 수액기·밸브 과도 상태, 습공기 응축수 모델은 포함하지 않는다. Nuri의 네 번째 출력은 냉매 정격 질량 유량이다. Simscape의 W는 응축수 유량으로, 기체 조건에서 0이다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 기체 조건의 신호 포트 개수 불일치 | R4에 응축수 출력이 남았다. | L2를 압축기 신호, R1~R4를 출력, R5·R6을 증발기 기체로 연결했다. | 해결 |
| 5번의 1 ms 과도 시험 미수렴 | 1.18447 μs에서 Simscape 기체측 포트 대류 방정식의 비선형 잔차가 남았다. | 1~4번만 1 ms 실행을 마쳤다. 5번을 포함한 정격 검사는 초기화 시각만 실행한다. | 결정 대기 |
| CLI에서 NuriHeat3D를 찾지 못함 | 기본 경로 예시에 3D 패키지 일부가 빠졌다. | 설치된 NuriHeat3D와 NuriSolid3D를 실행 환경의 패키지 경로에 넣어 통과했다. | 해결 |

## 질문

없음
