# 507b 기체·열액체 열교환기 유로 보고서

## 구현한 것

[Heat Exchanger Interface (G)](https://www.mathworks.com/help/hydro/ref/heatexchangerinterfaceg.html), [Heat Exchanger Interface (TL)](https://www.mathworks.com/help/hydro/ref/heatexchangerinterfacetl.html), [Specific Dissipation Heat Exchanger Interface (G)](https://www.mathworks.com/help/hydro/ref/specificdissipationheatexchangerinterfaceg.html), [Specific Dissipation Heat Exchanger Interface (TL)](https://www.mathworks.com/help/hydro/ref/specificdissipationheatexchangerinterfacetl.html)를 `heat_interfaces.jl`에 구현했다. 압축성을 켜면 두 반쪽의 압력 강하와 질량·에너지 축적을 푼다. 끄면 양단 질량 유량 합을 0으로 두고 내부 온도를 적분한다. 기체 포트는 유속에 의한 전엔탈피, 열액체 포트는 풍상 내부에너지와 압력 일을 포함한다.

## 테스트 결과

`simscape_lib_fluid_systems_heat_interfaces()`로 이 PC의 MATLAB R2026a에서 각 회로를 실행했다. 기체와 열액체에서 각 64회로, 최초 0.02초의 101시점과 밀집·희소 풀이를 확인했다. 양단 질량·에너지 유량, 열 포트·양단 온도, 두 물리 신호를 대조했다. 참조 신호 최대 크기로 정규화한 오차는 7.60×10⁻⁸ 이내였다. 영 신호는 절대 오차 10⁻¹⁰, 작은 전도 유량은 10⁻⁸ W 기준이다.

| 검사 | 결과 |
|---|---:|
| 단위 검사 및 잔차 야코비안 | 770/770 |
| Simscape 비교 및 질량 수지 | 3,288/3,288 |
| CLI 예제 | 4/4 |
| 참조 CSV 재생성 | 128개 SHA-256 일치 |

기본 유로는 압력 손실 계수, Haaland, Darcy 마찰표, Euler 수 표와 열전달계수 상수, Gnielinski, Colburn 및 Nusselt 수 표를 지원한다. 비방열량 유로는 기준 압력·온도에서 얻은 유량 대 압력차 표를 입구 밀도로 보정한다. 35~44번은 압축성, 45~52번은 층류·천이·난류, 53~64번은 열전달 면적·길이, 마찰, 사용자 표와 영유량 근처의 평활화를 검사한다. 열 포트 온도는 흐름 방향에 따른 입구 온도다. 같은 압력에서 기체 24번의 초기 열 포트 온도는 304.075 K다.

```sh
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/heat_exchanger_interface_g.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/heat_exchanger_interface_tl.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/specific_dissipation_heat_exchanger_interface_g.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/specific_dissipation_heat_exchanger_interface_tl.toml
julia --project=. benchmarks/lib_fluid_systems/bench_heat_interfaces.jl
```

## 명세와 다른 점

기체는 완전 기체, 열액체는 기존 물 물성표 조건에서 비교했다. 충격파·질식, 두상 전이, 한꺼번에 여러 압력원이 변하는 경우와 압력차 표의 상단을 넘는 운전은 확인하지 않았다. 표의 상한에서 압력차가 일정해지면 압력원 둘만으로 유량이 유일하게 결정되지 않을 수 있다. 507a와의 연결은 별도 시험 대상이다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 고정 질량의 액체 출구 에너지 오차 6.29×10⁻⁶ | 유로 양단 평균 압력을 등적비열 계산에 그대로 사용했다. | 온도와 등적 압력 변화량을 함께 적분하고 물성표로 비열을 구했다. | 해결 |
| 기체 37·38번 회로의 첫 시도에서 특이행렬 | 빠른 압력 변화 중 명시적 적분의 중간 단계에서 대수 풀이가 실패했다. | 압축성 기체에는 최대 0.00002초 간격을 두고 액체에는 BDF를 사용한다. 제한 없는 초기 시도에서는 문제가 남는다. | 우회 |
| 질량 유량 편미분 검사 32건 불일치 | 작은 운동에너지 차를 큰 전엔탈피에서 뺄 때 중앙차분의 반올림 오차가 컸다. | 유량 열은 두 간격을 조합한 4차 중앙차분으로 확인했다. 허용 오차는 유지했다. | 해결 |

## 질문

없음
