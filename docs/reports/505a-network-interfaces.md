# 505a 유체 계통 인터페이스 5종 보고서

## 구현한 것

열액체와 등온 액체, 2상과 열액체, 2상과 기체, 기체와 습공기, 2상과 습공기 경계를 구현했다. 양쪽 압력을 일치시키고 질량 유량의 합을 영으로 둔다. 열역학적 상태를 함께 푸는 두 포트에서는 온도도 맞춘다. 각 유체의 엔탈피 기준이 다르므로 두 포트로 들어오는 에너지 유량의 합은 왼쪽 질량 유량과 양쪽 총엔탈피 차이의 곱이다. 정지한 습공기의 수증기 확산도 남겨 두었다.

2상 영역은 뉴턴 반복 도중 포화선을 넘을 수 있다. 수렴한 출력에서 액체 또는 증기 여부를 검사한다. 습도는 상대습도·비습도·몰분율·습도비·습구 온도로 지정하며 범위를 벗어나면 경고·제한·오류 중 하나를 선택한다. Simscape Fluids R2026a의 Fluid Network Interfaces에 있는 다섯 블록의 식을 참고해 구현했다.

## 테스트 결과

`simscape_lib_fluid_systems_network_interfaces()`로 이 PC의 MATLAB R2026a에서 각 회로를 실행했다. 압력이 200 kPa인 공급원과 압력이 변하는 회수조 사이에 경계와 유동 저항을 배치했다. 회수조의 압력을 190 kPa와 210 kPa 중심에서 5 kPa씩, 반전에서는 200 kPa 중심에서 12.5 kPa씩 변화시켰다. 총 26회에 걸쳐 101시점마다 양쪽 질량 유량, 경계 압력·온도, 에너지 유량과 습공기 수증기 유량을 대조했다.

| 검사 | 결과 |
|---|---:|
| 부품 단위 검사와 중심 차분 야코비안 | 414/414 |
| Simscape 대조와 보존 검사 | 356/356 |
| 신호 168개의 최대 정규화 오차 | 8.60e-12 미만 |
| CLI 예제 | 5/5 |

정규화 오차는 각 신호에 대해 최대 절대 차이를 기준 신호의 최대 절댓값으로 나눈 값이다. 허용값은 1e-7이다. 전 구간의 질량 유량 차이는 1e-12 kg/s 미만이고 공급 압력과 경계 압력 차이는 1e-6 Pa 미만이다. 정지 시의 에너지 유량과 수증기 확산도 검사했다.

```sh
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/interface_tl_il.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/interface_g_ma.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/interface_2p_tl.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/interface_2p_g.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/interface_2p_ma.toml
julia --project=. benchmarks/lib_fluid_systems/bench_network_interfaces.jl
```

## 명세와 다른 점

기체는 완전 기체, 습공기는 건공기와 수증기, 2상 유체는 아임계 물 표를 사용했다. 미량 기체와 비말은 제외한다. TL-H의 게이지압 및 체적 유량 환산, 잘못된 상과 잘못된 습도의 진단은 Julia에서 확인했다. Simscape 대조는 위 다섯 쌍의 정상 범위에 한정한다. 전체 저장소 회귀와 병합은 별도로 관리한다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 2상 경계의 에너지 유량이 1,000배 차이 | 2상 센서의 기본 출력 단위가 kW | Simscape 출력 변환기에 W를 명시하고 기존 15개 기준 표의 10,908개 수치를 전후 대조했다. | 해결 |
| 정지해도 수증기 유량이 영이 아님 | 비습도가 다른 절점 사이의 확산 | 전도도를 넣은 양방향 수증기 수지와 독립 정지 해를 대조했다. | 해결 |

## 질문

없음
