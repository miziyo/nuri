# 500l 등온 액체·열액체·습공기 T·Y·십자 이음 보고서

## 구현한 것

[T 이음](https://www.mathworks.com/help/hydro/ref/tjunctionil.html) 3종에 Crane, 사용자 지정 손실, 포트별 고정 저항을 추가했다. [Y 이음](https://www.mathworks.com/help/hydro/ref/yjunctionil.html) 3종에는 B 기준의 사용자 지정 합류·분기를, [십자 이음](https://www.mathworks.com/help/hydro/ref/crossjunctionil.html) 3종에는 직진·회전 계수와 14가지 유동 배치를 넣었다. 이음으로 들어가는 유량을 양수로 정의한다. 각 포트의 질량 유량 합은 0이며 열액체는 에너지, 습공기는 에너지와 수증기 유량도 보존한다.

기준 포트 r의 손실 계수는 0이다. 나머지 포트는 q = 2ρ̄Aᵢ²(pᵢ−pᵣ)/Kᵢ로 두고 ṁᵢ√(ṁᵢ²+ṁₗ²) = q를 유량에 대해 풀었다. 작은 압력차에서 두 제곱근의 차를 취하지 않도록 유리화했다. 포트별 고정 저항은 중앙의 공통 절점에 국부 저항 3개를 연결해 계산한다. 이때 중앙 압력도 미지수다. 습공기는 [습공기 이음](https://www.mathworks.com/help/hydro/ref/tjunctionma.html)의 포트별 전엔탈피와 유출 온도, 질량 분율을 함께 풀었다.

## 테스트 결과

`simscape_lib_fluid_systems_junctions()`로 이 PC의 MATLAB R2026a에서 각 회로를 실행했다. 각 유체에서 T 24개, Y 4개, 십자 22개로 총 150개 회로를 구성했다. 압력과 온도를 고정하고 밀집 및 희소 풀이로 각각 0~1초 101시점의 모든 포트 신호를 비교했다. 비영 신호의 최대 차이를 해당 신호의 최대 절댓값으로 나누었다. 각 시각의 질량·에너지·수증기 수지도 검사했다.

| 검사 | 결과 |
|---|---:|
| 단위 검사와 야코비안 차분 | 419/419 |
| 밀집·희소 회로 비교 | 3,564/3,564 |
| 명령줄 예제 | 9/9 |
| 기준 CSV 재생성 | 150개 SHA-256 일치 |

최대 상대 오차는 등온 액체 십자 이음 9번의 D 유량에서 1.10e-10 이하였다. 단면적 0.00033 m²와 0.00016 m²를 섞고 열액체의 1 Pa, 습공기의 4 Pa 이내 압력차, 온도·습도가 다른 입구의 혼합을 포함했다.

십자 이음에서 B 또는 D를 기준으로 한 고정 초기 배치도 R2026a는 사용자 지정 벡터의 첫 원소를 썼다. 2번 회로에서 직진·회전 손실을 [0.65, 0.84], [1.7, 1.4]로 주면 압력차와 유량에서 역산한 값은 0.65와 1.7이었다. 기본값 `coefficient_index = "r2026a"`는 이 조건을 재현한다. `"by_axis"`로 지정하면 문서의 축 구분을 따라 0.84와 1.4를 선택한다. 직각·맞충돌의 기준과 회전 대칭도 별도로 확인했다.

```sh
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/t_junction_il.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/y_junction_il.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/cross_junction_il.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/t_junction_tl.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/y_junction_tl.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/cross_junction_tl.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/t_junction_ma.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/y_junction_ma.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/cross_junction_ma.toml
julia --project=. benchmarks/lib_fluid_systems/bench_junctions.jl
```

## 명세와 다른 점

`configuration`은 사용자가 지정한 고정 배치다. 자동 배치 전환이나 전환 중의 시간 완화, 유체 관성은 구현하지 않았다. Y와 십자 이음은 사용자 지정 손실 방식이며 제조사 블록의 기본 Idel'chik 상관식은 미지원이다. T의 Rennels 상관식과 습공기의 미량 기체·물방울도 제외했다. 101시점의 정상 운전 비교로 시변 유동의 배치 전환을 검증할 수 없다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 열액체·습공기 합류에서 오차 | 포트 물성의 산술 평균과 절점 온도를 사용했다 | 면적 가중 밀도와 액체의 동점도가 아닌 점도 표를 썼다. 습공기의 유출 온도를 풀었다 | 해결 |
| 포트 저항의 습공기 3조건에서 최대 약 5.1e-5 차이 | 이음과 개별 저항의 유출 엔탈피 계산에 같은 비습도를 넣었다 | 개별 저항은 내부 비습도로 두 항을 구하고, 분기 손실식은 정적 항에 포트 비습도를 썼다 | 해결 |
| 습공기 T 고정 저항 초기화 실패 | R2026a에서 125 kPa 기준 중앙 절점의 초기 압력 풀이가 특이해졌다 | 13~18번은 압력차를 유지하고 기준을 101,325 Pa로 옮겼다 | 원래 조건 미검증 |
| 유출 온도 야코비안 검사의 차이 | 293.15 K는 선형 보간의 기울기가 바뀌는 절점이다 | 해당 절점에서 오른쪽 미분과 구간 안 중심 차분을 각각 비교했다 | 해결 |

## 질문

없음
