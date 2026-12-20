# 502k 단동·복동 공압 작동기 (G, MA) 보고서

## 구현한 것

`pneumatic_actuators.jl`에서 `TranslationalMechanicalConverterG`, `TranslationalMechanicalConverterMA`를 피스톤 방향에 맞춰 조립한다. 반대쪽 체적은 V₀B + S_B(L − ε x)다. 복동에서 물성을 공유할 때만 두 챔버를 무한 저항으로 연결한다. 습공기 챔버의 내부 진단 신호와 외부 변위 신호를 분리한다.

## 테스트 결과

`simscape_lib_fluid_systems_pneumatic_actuator()`로 이 PC의 MATLAB R2026a에서 각 회로를 실행했다. 기체와 습공기의 단동·복동 조합마다 5회로씩 실행했다. 1~3번은 기본·반대 방향·상한 접촉, 4번은 사체적·입구 면적·공급 온도 변경, 5번은 주변 압력 150 kPa, 습공기의 초기 상대 습도 변경과 복동 물성 연결 분리다. 각 회로에서 0~1초 동안 101시점의 질량·에너지 유량, 포트 압력과 온도, 축력, 변위, 습공기 수증기 유량을 대조했다.

| 검사 | 결과 |
|---|---:|
| 단위 검사, 밀폐 질량·에너지·수증기 수지 | 688/688 |
| Simscape 20회로, 속도 적분, 압력에 의한 힘 평형 | 295/295 |
| CLI 실행 | 4/4 |

기준 신호의 최대 절댓값으로 나눈 최대 절대 오차는 7.91e-8 이하다. 수증기 유량은 1.66e-8 이하다. 한계는 접촉 시 축력 1e-6, 유량 3e-7, 나머지 5e-8이다. 059e1과 같은 `moist_air_tables.csv`를 습공기 물성표로 사용한다. 단위 시험에서는 유출입이 없는 챔버에서 pV = mRT와 m cᵥ dT/dt = Q − p dV/dt를 직접 검사한다.

```sh
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/single_acting_actuator_g.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/single_acting_actuator_ma.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/double_acting_actuator_g.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/double_acting_actuator_ma.toml
julia --project=. benchmarks/lib_fluid_systems/bench_pneumatic_actuator.jl
```

## 명세와 다른 점

속도에서 변위를 적분한다. 외부 변위 입력, 미량 기체, 비말은 지원하지 않는다. 각기 다른 물성표를 동시에 쓴 회로와 과포화 응축 과정은 이번 대조 범위에 포함되지 않았다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 습공기 내부 변환기의 출력이 변위 외에 10개 더 나온다 | 압력·습도 등 진단 출력이 있는 Foundation 변환기를 그대로 사용했다 | 물성 갱신과 지배식은 변환기에 위임하고 내부 진단 출력만 감추는 부품을 추가했다 | 해결 |

## 질문

없음
