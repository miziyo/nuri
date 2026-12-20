# 502i 단동·복동 열액체 작동기 (TL) 보고서

## 구현한 것

`tl_linear_actuators.jl`에서 기계 변위로 양쪽 체적을 계산한다. 압축성 챔버에는 `TranslationalMechanicalConverterTL`을 쓴다. `volume_driven_chamber.jl`은 압축성을 끌 때 ṁ = ρ_nom dV/dt로 유량을 정하고, 온도 변화율에 따른 보조 압력 변화율을 β α dT/dt로 계산한다. 각 챔버의 열 포트와 선택적인 마찰·끝단 쿠션을 조립한다.

## 테스트 결과

`simscape_lib_fluid_systems_thermal_actuator()`로 이 PC의 MATLAB R2026a에서 각 회로를 실행했다. 단동과 복동에 각각 기본·역방향·접촉·저항을 통한 압축·마찰·공칭 상태 변경·쿠션 회로를 사용했다. 각 회로는 1초 동안 101시점에서 각 측 질량·에너지 유량, 축력과 변위를 비교한다. 공간 격자는 사용하지 않는다.

| 검사 | 결과 |
|---|---:|
| 단위 검사와 열 수지 | 576/576 |
| Simscape 14회로와 별도 운동학 검사 | 131/131 |
| 기존 502c 쿠션 회귀 | 130/130 |
| 열액체 물성 설정 분리 전후 502c 기준 파일의 바이트 일치 | 10/10 |
| CLI 실행 | 2/2 |

신호별 최대 절대 오차를 해당 기준 신호의 최대 절댓값으로 나눴다. 접촉 회로의 축력은 최대 3.67e-8 (한계 1e-6), 그 외는 최대 3.66e-9 (한계 5e-8)다. 복동 7번만 Simscape의 상대·절대 적분 허용값을 모두 1e-9로 두었다. 1e-8로 독립 실행한 궤적과의 차이는 같은 척도로 최대 1.38e-9였다.

```sh
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/single_acting_actuator_tl.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/double_acting_actuator_tl.toml
julia --project=. benchmarks/lib_fluid_systems/bench_thermal_actuator.jl
```

## 명세와 다른 점

압축성을 끈 경우 각 챔버 보조 압력의 초기값은 초기 연결 압력에 맞춰 직접 지정한다. 시험은 한 종류의 물 물성을 썼다. 서로 다른 액체 물성, 외부 변위 입력은 검증하지 않았다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 쿠션 7번에서 뉴턴 반복이 수렴하지 않았다 | 전진·후진 방향 압력차가 반복마다 크게 뒤집혔다 | 압력차가 0을 통과하는 보정에만 감쇠를 적용하고 양방향과 기존 쿠션을 재검증했다 | 해결 |
| 복동 7번에서 Simscape가 초기 시각 부근에서 멈췄다 | 두 쿠션을 함께 쓸 때 미소 유량에서 최소 시간 간격에 도달했다 | 해당 회로의 적분 허용값을 명시하고 두 설정의 결과를 비교했다. 최소 시간 간격 도달은 오류로 처리한다 | 비교 통과 |

## 질문

없음
