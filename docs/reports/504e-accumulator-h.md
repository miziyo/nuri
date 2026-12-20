# 504e 구형 유압 축압기의 압력과 접촉 감쇠 보고서

## 구현한 것

`accumulator_h.jl`에서 [가스식](https://www.mathworks.com/help/hydro/ref/gaschargedaccumulator.html)과 [스프링식](https://www.mathworks.com/help/hydro/ref/springloadedaccumulator.html)의 유입 체적 유량을 적분한다. 가스식은 예압과 대기압의 합에 다방 압축식을 적용한 뒤 대기압을 빼서 게이지 압력을 돌려준다. 스프링식은 액체 체적에 선형인 압력을 쓴다. 두 종류 모두 행정 밖에서 접촉 강성을 더하고 침투가 늘어날 때만 감쇠를 적용한다.

## 테스트 결과

`simscape_lib_fluid_systems_accumulator_h()`로 이 PC의 MATLAB R2026a에서 각 회로를 실행했다. 각 20회로에서 정지·충전·방전, 양쪽 끝단 접촉과 이탈, 다방 지수, 외부 저항을 통한 압력 지령을 시험했다. 체적 유량·질량 유량·게이지 압력을 0초부터 1초까지 10 ms 간격으로 기록하고 밀집·희소 해법으로 대조했다.

| 검사 | 결과 |
|---|---:|
| 단위 검사 | 151/151 |
| Simscape 비교와 독립 해 | 696/696 |
| CLI 예제 | 2/2 |
| 참조 CSV 재생성 | 40개 SHA-256 일치 |

0이 아닌 신호의 최대 상대 오차는 5.32×10⁻⁹ 미만이다. 스프링 19번은 3.4 MPa 공급으로 상한에 닿는다. 접촉 전 유량은 지수함수다. 접촉 후에는 침투 체적 z에 대해 dt/dz = (10⁹ + 3×10¹¹ z)/(1.3×10⁶ − 7.4×10⁹ z)를 적분하고 이분법으로 z를 구했다. 독립 해와 유량의 차이를 초기 유량으로 나누면 최댓값은 Julia 1.97×10⁻¹¹, R2026a 8.31×10⁻¹⁰ 미만이었다.

```sh
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/gas_charged_accumulator_h.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/spring_loaded_accumulator_h.toml
julia --project=. benchmarks/lib_fluid_systems/bench_accumulator_h.jl
```

## 명세와 다른 점

절대 압력이 양수이고 가스 체적이 양수인 구간에서 비교했다. 가스 투과, 마찰이나 외부 열전달은 모델에 들어 있지 않다. R2026a에서 제거 예정인 구형 유압 도메인에 해당한다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 희소 해법의 초기 가스 체적 오류 | 희소 구조 탐색이 액체 체적에 1 m³ 이상을 더했다 | 구조 탐색 시 가능한 압력·유량 결합만 기록하고 실제 압력 계산의 체적 제한은 유지했다 | 해결 |
| 스프링 19번의 유량 상대 오차 1.21×10⁻⁷ | 상한 접촉 부근에서 적분 오차가 컸다 | 상대·절대 적분 허용치를 10⁻¹²과 10⁻¹⁶으로 낮추고 독립 해를 추가했다. 기존 비교 기준 10⁻⁷을 유지했다 | 해결 |
| 하한 통과 후 R2026a 중단 | 9번 방전 지령에서 절대 압력이 0 이하로 떨어졌다 | 실제 비교 회로의 유량은 −0.00035 m³/s로 설정했다. 압력 범위를 벗어나면 오류가 발생하는지 단위 시험으로 확인했다 | 해결 |

## 질문

없음
