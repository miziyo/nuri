# 502f 단동·복동 위치 기반 직선 작동기 (IL-PB) 보고서

## 구현한 것

`packages/NuriNetwork/src/lib_fluid_systems/il_position_actuators.jl`에 두 기준점과 피스톤 사이에서 길이를 읽는 챔버·쿠션·하드 스톱을 조립했다. 포트 길이 L에서 로드 길이를 뺀 값을 신장 변위로 사용한다. 단동 수축형에서는 행정에서 이 변위를 뺀 값을 출력한다. [단동 설명](https://www.mathworks.com/help/hydro/ref/singleactingactuatorilpb.html)과 [복동 설명](https://www.mathworks.com/help/hydro/ref/doubleactingactuatorilpb.html)의 포트와 R2026a에서 얻은 실제 출력으로 확인했다.

## 테스트 결과

`simscape_lib_fluid_systems_position_actuator()`로 이 PC의 MATLAB R2026a에서 각 회로를 실행했다. 단동과 복동 각각 8조건에서 1초간 101시점의 유량, 힘과 피스톤 변위를 비교했다. A는 3 MPa, B는 1.2 MPa다. 기본·역주행·상한·하한은 해석해와도 비교했다. 나머지는 압축성, 마찰, 기본 쿠션, 로드 70 mm와 행정 60 mm인 쿠션이다.

| 검사 | 결과 |
|---|---:|
| 단위 검사 | 154/154 |
| 16회로 Simscape·해석해 비교 | 140/140 |
| 단동·복동 예제 실행 | 2/2 |
| 접촉력 최대 정규화 오차 | 3.56e-8 이하 |
| 그 밖의 신호 최대 정규화 오차 | 5.31e-9 이하 |

신호별 최대 절대 차이를 기준 신호의 최대 절댓값으로 나눴다. 접촉력 한계는 1e-6, 나머지는 1e-8이다. 접촉 강성은 1e8 N/m다. 공간 격자는 쓰지 않는다. 단위 검사에서 기준 위치를 −1, 0, 1.75 m로 옮겨도 챔버 길이의 합이 행정과 일치하며 모순된 초기 길이는 거부하는지 검사했다.

```sh
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/single_acting_actuator_il_pb.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/double_acting_actuator_il_pb.toml
julia --project=. benchmarks/lib_fluid_systems/bench_position_actuator.jl
```

## 명세와 다른 점

기본 평활 접촉을 비교했다. 초기 길이는 기본적으로 로드 길이로 정한다. 외부에서 초기 길이를 지정하는 Julia 회로는 `initial_length_m=nothing`으로 내부 지정을 해제할 수 있다. Simscape의 초기 목표 우선순위 최적화는 지원하지 않는다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 로드 70 mm, 행정 100 mm에서 계산을 시작하지 못했다 | R2026a는 단동과 복동 모두 로드 길이가 행정 이상이어야 한다 | 두 모델에서 제약을 재현했다. 같은 입력을 거부하는 검사를 추가하고 행정 60 mm에서 다시 비교했다 | 해결 |

## 질문

없음
