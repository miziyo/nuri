# 508a 기체·열액체 열교환기 10종 보고서

## 구현한 것

[Heat Exchanger (G)](https://www.mathworks.com/help/hydro/ref/heatexchangerg.html), [Heat Exchanger (TL)](https://www.mathworks.com/help/hydro/ref/heatexchangertl.html), [Heat Exchanger (G-G)](https://www.mathworks.com/help/hydro/ref/heatexchangergg.html), [Heat Exchanger (G-TL)](https://www.mathworks.com/help/hydro/ref/heatexchangergtl.html), [Heat Exchanger (TL-TL)](https://www.mathworks.com/help/hydro/ref/heatexchangertltl.html), [Specific Dissipation Heat Exchanger (G)](https://www.mathworks.com/help/hydro/ref/specificdissipationheatexchangerg.html), [Specific Dissipation Heat Exchanger (TL)](https://www.mathworks.com/help/hydro/ref/specificdissipationheatexchangertl.html), [Specific Dissipation Heat Exchanger (G-G)](https://www.mathworks.com/help/hydro/ref/specificdissipationheatexchangergg.html), [Specific Dissipation Heat Exchanger (G-TL)](https://www.mathworks.com/help/hydro/ref/specificdissipationheatexchangergtl.html), [Specific Dissipation Heat Exchanger (TL-TL)](https://www.mathworks.com/help/hydro/ref/specificdissipationheatexchangertltl.html)를 `heat_exchangers.jl`에 구현했다. 하나 또는 두 유로의 압력 강하와 내부 에너지는 507b, 유용도와 비방열량은 507a를 사용한다. 내부 입구 온도에 대한 열수지와 유량·온도에 따른 열전달률의 미분을 회로망의 잔차 및 야코비안에 함께 넣었다.

## 테스트 결과

`simscape_lib_fluid_systems_heat_exchangers()`로 이 PC의 MATLAB R2026a에서 각 회로를 실행했다. 기체, 열액체, 기체·기체, 기체·열액체, 열액체·열액체에서 각각 유용도 24회로와 비방열량 21회로를 비교했다. 각 0.02초, 101시점의 양단 질량 유량, 에너지 유량, 온도 및 각 유로가 받은 열을 확인했다. 두 선형 풀이를 모두 검사했다. 참조 신호 최대 크기로 나눈 오차의 최댓값은 1.365×10⁻⁸ 미만이었다. 최대 크기 10⁻¹⁰ 미만인 영 신호에 대한 절대 오차는 7.90×10⁻²³ 이하, 0.1 W 미만의 작은 에너지 유량에 대한 오차는 2.14×10⁻¹⁰ W 이하였다.

| 검사 | 결과 |
|---|---:|
| 단위 검사와 열수지 야코비안 | 682/682 |
| Simscape 비교와 질량·열수지 | 7,310/7,310 |
| CLI 예제 | 10/10 |
| 참조 CSV 재생성 | 225개 SHA-256 일치 |

`side_1`, `side_2`, `transfer`를 각각 하나의 TOML 표로 지정한다. 제어측이 있는 두 포트형은 두 번째 유체의 온도를 열 포트로, 열용량 유량과 열전달계수 또는 비열과 질량 유량을 신호로 받는다. 네 포트형에서는 두 번째 유로의 방정식을 푼다. 15·16번은 압축성 유로, 유용도 방식의 17~24번은 셸·관식, 네 종류의 직교류, 유용도 표 및 벽 열용량을 비교한다. 벽이 있는 회로는 열용량을 끄고 초기 대수 평형을 독립적으로 푼 다음 그 운전점으로 초기화한다. 비방열량 방식의 17~21번은 유로별로 다른 영유량 문턱을 사용한다.

```sh
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/heat_exchanger_g.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/heat_exchanger_tl.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/heat_exchanger_g_g.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/heat_exchanger_g_tl.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/heat_exchanger_tl_tl.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/specific_dissipation_heat_exchanger_g.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/specific_dissipation_heat_exchanger_tl.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/specific_dissipation_heat_exchanger_g_g.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/specific_dissipation_heat_exchanger_g_tl.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/specific_dissipation_heat_exchanger_tl_tl.toml
julia --project=. benchmarks/lib_fluid_systems/bench_heat_exchangers.jl
```

## 명세와 다른 점

기체는 완전 기체, 열액체는 물의 기존 물성표다. 결빙·상변화·질식은 포함하지 않는다. R2026a는 영유량에서 비방열량 표가 열용량 유량을 넘으면 경고하며 제한한 값을 쓴다. Julia 기본 모드는 정지 시 전달률이 0이고 `simscape_r2026a` 모드는 각 측에 같은 문턱을 적용한다. `capacity_check = "error"`는 수렴한 운전점에서 초과를 오류로 처리한다. 짧은 과도 응답 결과이며 임의의 회로·시간 구간에 대한 오차 보증은 아니다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 유량이 0일 때 기체의 비방열량 전달률이 참조보다 컸다. | 단독 열전달 부품의 문턱을 사용했다. | 유로 하나는 해당 유로의 문턱, 유로 둘은 두 값 중 작은 문턱을 사용하고 25회로에서 설정을 교차했다. | 해결 |
| 비방열량 유로를 압축성 없이 실행할 때 ode15s 및 ode23t가 최소 간격에서 멈췄다. | R2026a가 지정한 오차 내에서 가변 간격으로 진행하지 못했다. | 해당 계열의 정적 압력 회로는 고정 간격 ode14x로 0.00001초마다 풀어 20개 중 하나씩 저장했다. 압축성 회로는 ode15s를 쓴다. | 우회 |

## 질문

없음
