# 511a 수액기·축압기 (2P) 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_fluid_systems/receiver_2p.jl`에 `ReceiverAccumulator2P`를 추가했다. AV·BV는 증기, AL·BL은 액체 출구다. 어느 포트에서든 유입 절점의 건도로 두 상에 질량을 분배한다. 열 포트 H에서 벽 온도를 받고 출력 L로 액체 체적비를 보낸다.
- `packages/NuriNetwork/test/lib_fluid_systems/receiver_2p.jl`에서 질량·에너지 합, 상변화 방향, 열유속과 도함수, 잘못된 입력을 검사한다.
- `benchmarks/matlab/simscape_lib_fluid_systems_receiver_2p.m`으로 R2026a에서 생성한 `benchmarks/data/simscape_lib_fluid_systems_receiver_2p_*.csv`를 `benchmarks/lib_fluid_systems/bench_receiver_2p.jl`에서 비교한다.
- `examples/lib_fluid_systems/receiver_accumulator_2p.toml`은 과냉·과열 각 5 K인 물을 390 K 벽으로 가열한다.

[Receiver Accumulator (2P) 공식 문서](https://www.mathworks.com/help/hydro/ref/receiveraccumulator2p.html)의 두 상 질량·에너지 수지와 원통형 벽·계면 열전달식을 사용했다. 상태는 공통 압력, 액체와 증기의 질량, 각 상의 비내부에너지다. 압력 변화율은 체적으로 가중한 밀도 편미분과 총 질량·에너지 수지에서 계산한다. 표의 비체적 합으로 구한 질량 차이는 0.1초에 걸쳐 보정한다. 열용량 보정과 공통 압력식은 R2026a의 상태 기록으로 확인한 호환식이다.

기본 `conservative` 모드는 양쪽 내부에너지의 총변화율이 벽과 유체의 입력 전력 합과 같도록 한다. `simscape_r2026a` 모드는 각 상의 유효 질량에 포화 상태로 용기 체적의 0.01%를 차지하는 질량을 더한다. 이 모드는 저장 에너지 변화와 입력 전력이 그 보정량만큼 차이 난다.

## 테스트 결과

Julia 1.13.3의 프로젝트 지정 경로와 `--startup-file=no`를 사용했다. R2026a의 0~1초 101시점에 대해 액위, 압력, 각 상의 온도와 내부에너지, 벽 열유속의 신호별 최대 정규화 오차를 10⁻⁷과 비교했다. 가열·냉각, 0.5 MPa, 용기 체적 및 벽 열전달 변화, 포화 상태의 상변화, 순수 액체·증기 유입과 배출, 증발·응축 시간상수 0.025초, 건도 0.35의 유체를 액체 또는 증기 포트에 넣는 조건을 포함했다.

| 검사 | 결과 |
|---|---:|
| 단위 시험 | 1,178/1,178 |
| CLI 예제 | 1/1 |
| 조밀·희소 12회로 비교 | 216/216, 최대 3.071×10⁻¹⁰ 미만 |
| 통합 정리 규칙 및 공개 문서 | 8,516/8,516 |

```sh
julia --startup-file=no packages/NuriNetwork/test/lib_fluid_systems/receiver_2p.jl
julia --startup-file=no benchmarks/lib_fluid_systems/bench_receiver_2p.jl
julia --startup-file=no bin/nuri.jl run examples/lib_fluid_systems/receiver_accumulator_2p.toml
```

## 명세와 다른 점

별도 세부 명세는 없었다. 초기 압력과 액체 체적비, 과냉도·과열도로 초기화한다. 액체 체적비가 0.05~0.95 범위를 벗어나거나 임계압력을 넘는 경우, 한 상만 남는 동작과 질량비 직접 초기화는 지원하지 않는다. 기준 유체는 프로젝트의 물 표다. 전체 저장소 회귀 시험은 별도다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 비포화 초기 압력 변화가 맞지 않음 | 두 상의 비체적 합만으로 압력을 계산하면 밀도 미분표를 쓰는 순간 응답과 달라짐 | 밀도 미분을 체적으로 가중하고 0.2 ms 출력 간격으로 변화율을 대조했다. | 해결 |
| 포화 냉각 시 액위·에너지 오차 | 탱크 내 상변화 중간 에너지를 출구에도 사용함 | 각 단일상에 해당하는 포화 한계를 체적과 출구에 적용했다. | 해결 |
| 습증기 유입 시 두 상에 배분되는 에너지가 다름 | 순에너지 유량을 순질량 유량으로 나눈 값에 역류 평활화 효과가 들어감 | 포트 상태에서 건도를 계산하고 두 상의 에너지 합을 보존했다. | 해결 |

## 질문

없음
