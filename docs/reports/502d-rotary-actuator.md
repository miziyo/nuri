# 502d 단동·복동 회전 작동기 보고서

## 구현한 것

`packages/NuriNetwork/src/lib_fluid_systems/il_rotary_actuators.jl`에서 단동과 복동 작동기를 회전 기계 변환기, 하드 스톱, 각도 출력으로 조립했다. 각 챔버의 압력과 체적을 독립적으로 계산한다. 복동 B의 시작각은 A의 시작각에서 부호 있는 행정각을 뺀 값이다. 기본 설정은 두 챔버에 같은 유체 물성을 전파한다.

## 테스트 결과

`simscape_lib_fluid_systems_rotary_actuator()`로 MATLAB R2026a의 Single-Acting Rotary Actuator (IL), Double-Acting Rotary Actuator (IL)를 실행했다. 회로마다 101시점에서 A 유량, 토크, 각도를 대조했다. 복동에서는 B 유량도 비교했다.
A는 3 MPa, B는 1.2 MPa이며 회전 속도는 ±2 sin(2πt) rad/s다. 반대 방향과 상한 접촉을 포함한 비압축성 3조건은 해석해와도 비교했다. 압축성 조건은 두 챔버 앞에 별도 유동 저항을 놓는다.

| 검사 | 결과 |
|---|---:|
| 단위 검사 | 173/173 |
| 8회로 Simscape 및 해석해 비교 | 77/77 |
| 단동 접촉 토크 최대 정규화 오차 | 9.39e-7 이하 |
| 복동 접촉 토크 최대 정규화 오차 | 7.82e-8 이하 |
| 나머지 신호 최대 정규화 오차 | 4.03e-9 이하 |

정규화는 신호별 최대 절대 차이를 기준 신호의 최대 절댓값으로 나눈다. 접촉 토크 한계는 1e-6이며 나머지는 1e-8이다. 공간 격자는 쓰지 않는다.

```sh
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/single_acting_rotary_actuator_il.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/double_acting_rotary_actuator_il.toml
julia --project=. benchmarks/lib_fluid_systems/bench_rotary_actuator.jl
```

## 명세와 다른 점

각도는 상대 각속도에서 계산한다. 외부 신호로 각도를 주는 선택지는 구현하지 않았다. 기본 평활 접촉 모델을 검증했다. 다른 접촉 모델과 독립 유체 설정은 이번 Simscape 대조 범위 밖이다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 단동 접촉 토크가 허용치에 가까웠다 | 0.5초에서 기준 각도의 오차 1.61e-9 rad가 강성 1e6 N·m/rad로 증폭됐다 | 별도 Simscape 계산에서 상대 허용치를 1e-8, 1e-10, 2e-11로 줄이자 해석해 대비 토크 오차가 3.13e-5, 9.41e-7, 1.37e-8로 감소했다. 기준 CSV와 판정 한계는 유지했다 | 확인 |
| Simscape 추가 실험이 1e-12에서 시작되지 않았다 | 일관성 허용오차의 곱이 지원 하한보다 작았다 | 추가 실험에 2e-11을 사용했다 | 해결 |
| 체적 평형 검사 두 건에서 미세한 압력 변화가 생겼다 | 체적 변화율 계산 전에 밀도를 곱해 입력 유량의 반올림 순서가 달랐다 | 단위 검사에서 체적 변화율을 먼저 구했다. 별도로 축을 고정해 압력 상승과 유입 질량 보존을 검사했다 | 해결 |

## 질문

없음
