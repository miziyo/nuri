# 513a 냉동사이클의 정격 열부하와 순간 압축기 상태

후속 [독립 과도 해석 보고서](513a-refrigeration-cycle-thermal.md)에 정격 조건·입구 온도·속도만으로 열량을 예측한 별도 모드와 11개 운전점의 미달 내역을 기록했다. 아래 결과는 정격 및 측정 상태 입력 모드에 한정한다.

## 구현한 것

[System-Level Refrigeration Cycle (2P)](https://www.mathworks.com/help/hydro/ref/systemlevelrefrigerationcycle2p.html)의 냉방 부하와 COP로 지정하는 정격점과 냉매 상태를 입력받는 순간 압축기 계산을 구현했다. 이 PC에 설치된 R2026a의 `system_level_refrigeration_cycle.ssc`에서 축동력과 냉매 동력의 구분을 확인했다.

- `packages/NuriNetwork/src/lib_fluid_systems/refrigeration_cycle.jl`에서 저압 과열 증기와 고압 과냉 액체의 물성으로 h₁, h₃을 산출한다. 스로틀은 h₄=h₃이다. 축동력 P=Qe/COP, 유량 ṁ=Qe/(h₁−h₄), 압축 후 h₂=h₁+ηmP/ṁ, 방열량 Qc=Qe+ηmP로 계산한다. 등엔트로피 효율이 1을 넘는 조건은 거부한다.
- `packages/NuriNetwork/test/lib_fluid_systems/refrigeration_cycle.jl`에서 열 포트 부호, 물성 역산, 에너지 수지, 잘못된 입력을 검사한다.
- `benchmarks/matlab/simscape_lib_fluid_systems_refrigeration_cycle.m`은 기체측 저장조 4개와 물 냉매를 연결한다. 열교환기 정격 초기화의 냉매 비엔탈피와 양쪽 기체 질량 유량·비엔탈피를 `benchmarks/data/simscape_lib_fluid_systems_refrigeration_cycle_01.csv`부터 `05.csv`까지 기록한다.
- `benchmarks/lib_fluid_systems/bench_refrigeration_cycle.jl`에서 독립적으로 기체측 ṁΔh를 구해 두 열량과 동력·냉매 유량을 대조한다. 냉매측 네 비엔탈피도 따로 대조한다.
- `examples/lib_fluid_systems/system_level_refrigeration_cycle_2p.toml`은 열 포트 두 개에 연결한 100 W 냉방 예제다. 같은 폴더의 `refrigeration_cycle_compressor.toml`은 압축기 신호 입력 예제다.

## 테스트 결과

MATLAB R2026a에서 `addpath('benchmarks/matlab'); simscape_lib_fluid_systems_refrigeration_cycle()`로 재현한다. 기체측 입구는 293.15 K, 420 K이며 각각 0.1 kg/s다. 물 냉매는 90~105 kPa에서 증발하고 180~250 kPa에서 응축한다. 냉방 부하 60~150 W, 기계 효율 0.9~1, COP 3~5의 조합 5개를 검사했다.

| 시험 | 결과 |
|---|---|
| 정격 부하·열수지·입력·순간 압축기 검증 | 200/200 |
| 5개 회로의 밀집·희소 풀이 | 70/70 |
| 순간 압축기 대조 및 정현파 속도 신호 검증 | 165/165, 10/10 |
| 정격 열량·축동력·냉매 유량의 최대 상대 오차 | 4.208×10⁻¹³ 미만 |
| 네 비엔탈피의 최대 상대 오차 | 6.051×10⁻¹³ 미만 |
| 명령줄 예제 | 응축 131.666667 W, 증발 100 W, 축동력 33.333333 W, 유량 4.51903609×10⁻⁵ kg/s |

```sh
julia --project=. -e 'using Test, NuriNetwork; include("packages/NuriNetwork/test/lib_fluid_systems/refrigeration_cycle.jl")'
julia --project=. benchmarks/lib_fluid_systems/bench_refrigeration_cycle.jl
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/system_level_refrigeration_cycle_2p.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/refrigeration_cycle_compressor.toml
```

실제 실행은 저장소 지침의 Julia 1.13.3, `--startup-file=no`, 패키지별 `JULIA_LOAD_PATH`를 사용했다. 추가 검증은 `-O0`에서 실행했다.

### 5번 미수렴의 분리

기존 설정은 ode15s, 상대 허용치 10⁻¹⁰, 절대 허용치 10⁻¹³, 최대 간격 10 μs이다. 5번에서 1.184471 μs까지 진행한 후 적분기가 더 이상 간격을 줄이지 못했다. 원래 실행 기록에는 기체 포트 대류 방정식의 비선형 잔차가 남아 있다. 최소 간격 진단을 오류로 두고 다시 실행하니 같은 시각에서 실패했다.

- 최대 차수를 1·2·5로 바꾸거나, 야코비안을 수치·해석 및 조밀·희소로 바꿔도 같은 시각에 실패했다. Simscape 선형 대수를 조밀·희소로 바꿔도 결과가 같았다.
- 최대 간격을 1 μs로 줄이면 실패 지점만 18.4464 μs로 바뀌었다. 초기 간격의 변경만으로도 해결되지 않았다.
- 회로·운전점·상대 및 절대 허용치를 고정한 채 ode23t를 쓰면 다섯 회로 모두 1 ms를 완주했다. 과도 실측 스크립트는 이 설정을 쓴다. ode15s가 내부에서 간격을 거부한 정확한 기전은 확인하지 못했다.

MATLAB에서 아래 명령으로 별도 폴더에 재생성한다.

```matlab
addpath('benchmarks/matlab')
folder = fullfile(pwd,'local','513a','repeat');
if ~isfolder(folder)
    mkdir(folder)
end
simscape_lib_fluid_systems_refrigeration_cycle(folder,1:5,true)
```

### 순간 압축기 검증

`compressor_signals=true`를 설정하면 두 열 포트와 출력 1~4의 정격 동작을 유지하고 흡입·토출 압력 [Pa], 흡입 비엔탈피 [J/kg], 속도비를 입력받는다. 추가 출력 5~8은 순간 축동력 [W], 냉매 질량 유량 [kg/s], 토출 비엔탈피 [J/kg], 체적 효율이다. Julia 함수는 `NuriNetwork.cycle_compressor_point(cycle, inlet_Pa, outlet_Pa, inlet_J_kg, speed_ratio)`이다.

정격 h→u 역보간을 그대로 쓰면 1번 흡입 온도는 382.6979 K다. 실측은 382.6237 K였다. 포화 증기와 물성표 상한의 엔탈피 사이에서 위치를 구해 비체적을 먼저 예측하고 u=h−pv로 한 번 갱신하니 실측을 재현했다. 이 역산은 R2026a 출력과 대조한 수치 모델이다. 흡입 엔트로피가 같은 토출 엔탈피를 이분법으로 구한 후, 정격 등엔트로피 효율과 체적 효율식으로 토출 상태와 유량을 계산한다. 5번의 정격 흡입·토출 비체적비는 1보다 작아 체적 효율식의 보정 계수가 음수다. 이를 기하학적 틈새 용적비로 해석하면 안 된다.

| 비교 항목 | 결과 |
|---|---:|
| 5개 회로 × 3개 최대 간격 × 101시점 | 1,515개 상태 |
| 순간 축동력 최대 상대 오차 | 4.286×10⁻¹⁴ 미만 |
| 냉매 질량 유량 최대 상대 오차 | 1.688×10⁻¹⁴ 미만 |
| 토출 비엔탈피 최대 상대 오차 | 5.774×10⁻¹⁵ 미만 |
| 체적 효율 최대 상대 오차 | 1.755×10⁻¹⁴ 미만 |

`benchmarks/data/simscape_lib_fluid_systems_refrigeration_trace_*.csv` 15개에서 압력 두 개와 흡입 엔탈피만 읽어 계산하고 위 네 신호와 비교했다. 속도비는 1이다. 최대 간격 10·5·2.5 μs 사이의 Qc, Qe, Pwr 차이는 신호 크기의 2.065×10⁻¹² 미만이다. 5번의 관측 차수 log₂(첫 간격차/다음 간격차)는 각각 0.357, −0.779, 0.077로 간격을 줄여도 단조롭게 감소하지 않는다. 이 결과로 시간 적분의 수렴 차수는 확정할 수 없다.


5번의 초기 속도비를 0, 0.5, 1, 1.25로 바꾼 별도 Simscape 실험은 20건을 통과했다. 순간 축동력은 각각 0, 12.919583, 25.839165, 32.298956 W다. 이 PC의 재현 절차는 `local/513a/README.md`에 있다.

## 명세와 다른 점

열교환기 자체의 대조 대상은 **정격 초기 상태**다. 각 열교환기의 냉매측 입출구 비엔탈피와 기체측 정격 열량을 비교했다. Julia에서 101시점에 걸쳐 이 정격 부하가 일정함을 검사했다. 열교환기 정격 비교는 t=0에서 한 번이다. 외부 입력으로 재생한 압축기 상태와 두 열량의 Simscape 간격 간 차이는 0~1 ms에 걸쳐 검사했다.

Simscape의 순간 포트 Qc, Qe, Pwr는 정격량과 다르다. 최고 상대 차이는 각각 0.0613%, 0.0627%, 0.6208%였다. 이 값은 CSV와 검사 로그에 별도로 남겼다. 외부 기체망 동역학, 수액기·밸브 과도 상태, 습공기 응축수 모델은 포함하지 않는다. 두 압력과 흡입 엔탈피를 냉동사이클 전체에서 자체 예측하거나 순간 Qc, Qe를 독립 계산한 결과는 아니다. Nuri의 네 번째 출력은 냉매 정격 질량 유량이다. Simscape의 W는 응축수 유량으로, 기체 조건에서 0이다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 기체 조건의 신호 포트 개수 불일치 | R4에 응축수 출력이 남았다. | L2를 압축기 신호, R1~R4를 출력, R5·R6을 증발기 기체로 연결했다. | 해결 |
| 5번의 1 ms 과도 시험 미수렴 | 1.18447 μs에서 Simscape 기체측 포트 대류 방정식의 비선형 잔차가 남았다. | 기존 판정은 보존하고, ode23t에서 같은 허용치로 모든 회로의 1 ms 검사를 추가했다. | 우회 |
| 단일 완전혼합 기체로 순간 열량 역산 시 오차 | 열교환기 내부의 공간 분포를 단일 압력·질량으로 대체했다. | 5번에서 적분 열량 대비 잔차가 2.58×10⁻⁶에 달해 사용하지 않았다. | 받아들임 |
| CLI에서 NuriHeat3D를 찾지 못함 | 기본 경로 예시에 3D 패키지 일부가 빠졌다. | 설치된 NuriHeat3D와 NuriSolid3D를 실행 환경의 패키지 경로에 넣어 통과했다. | 해결 |

## 질문

없음
