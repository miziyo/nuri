# 502e 단동·복동 직선 작동기 (IL) 보고서

## 구현한 것

`packages/NuriNetwork/src/lib_fluid_systems/il_linear_actuators.jl`에서 한쪽 또는 양쪽 챔버, 하드 스톱과 변위 출력을 조립했다. 쿠션과 챔버 사이에서 마찰·누설에 쓰이는 압력을 읽는다. 단동은 주변 압력으로, 복동은 반대 챔버로 누설된다. 복동의 간극 지름은 두 면적의 평균으로 계산한다.

## 테스트 결과

`simscape_lib_fluid_systems_linear_actuator()`로 이 PC의 MATLAB R2026a에서 각 회로를 실행했다. A 3 MPa, B 1.2 MPa에서 속도 ±0.02 sin(2πt) m/s를 가하고 1초간 101시점에서 유량, 힘, 변위를 비교했다. 7조건은 정방향, 역방향, 상한 접촉, 압축성, 마찰, 환형 간극 누설, 쿠션이다. 처음 세 조건은 해석해와도 비교했다. 복동 쿠션 회로는 마찰도 켰다.

| 검사 | 결과 |
|---|---:|
| 단위 검사 | 214/214 |
| 14회로 Simscape·해석해 비교 | 116/116 |
| 단동·복동 예제 실행 | 2/2 |
| 접촉력 최대 정규화 오차 | 1.28e-8 이하 |
| 그 밖의 신호 최대 정규화 오차 | 4.74e-9 이하 |

신호별 최대 절대 차이를 기준 신호의 최대 절댓값으로 나눴다. 접촉력 한계는 1e-6, 나머지는 1e-8이다. 접촉 강성은 두 풀이기에서 동일하게 1e8 N/m로 설정했다. 기본값은 1e10 N/m다. 공간 격자는 쓰지 않는다.

```sh
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/single_acting_actuator_il.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/double_acting_actuator_il.toml
julia --project=. benchmarks/lib_fluid_systems/bench_linear_actuator.jl
```

## 명세와 다른 점

변위는 내부에서 계산한다. 외부 변위 신호는 지원하지 않는다. 기본 평활 접촉과 단일 유체를 비교했다. 서로 다른 유체를 사용할 때는 챔버 간 누설을 허용하지 않는다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 첫 탐색 회로에서 체적이 음수가 됐다 | 속도원의 병진 포트 방향이 뒤집혔다 | 포트 방향을 바로잡고 14회로를 다시 계산했다. 변위와 유량 부호는 별도 식으로도 확인했다 | 해결 |
| 누설 조건에서 Simscape가 경고했다 | 내장 누설 옵션은 향후 삭제 예정이다 | R2026a의 실제 결과와 환형 층류 누설을 대조했다 | 확인 |

## 질문

없음
