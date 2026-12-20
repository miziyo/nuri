# 503d 원심 펌프 (IL, TL) 보고서

## 구현한 것

`centrifugal_pumps.jl`에 [등온 액체](https://www.mathworks.com/help/hydro/ref/centrifugalpumpil.html)와 [열액체](https://www.mathworks.com/help/hydro/ref/centrifugalpumptl.html)의 해석식 모델을 구현했다. 차단점, 정격점, 최대 유량에서 양정 곡선을 정하고 범위를 벗어나면 양 끝의 기울기로 연장한다. 회전 속도와 임펠러 지름비를 적용하고 저속에서 토크의 특이점을 피한다. 같은 이름의 단위 시험, 아래 CLI 예제와 `bench_centrifugal.jl`을 추가했다.

## 테스트 결과

`simscape_lib_fluid_systems_centrifugal()`로 이 PC의 MATLAB R2026a에서 각 회로를 실행했다. 각 유체에서 지정 유량 11개와 펌프가 직접 유량을 정하는 직렬 저항 시험 2개를 대조했다. 정지, 역류, 역회전, 차단점, 최대 유량 초과, 지름비와 회전 방향 변경을 포함한다. 회로마다 101시점에서 유량·압력·토크를, 열액체에서는 열 수지에 쓰는 에너지 유량과 온도도 확인했다.

| 검사 | 결과 |
|---|---:|
| 단위 검사 | 387/387 |
| Simscape와의 대조 및 회로 검사 | 273/273 |
| CLI 예제 | 2/2 |
| 26개 참조 CSV 재생성 | 26개 일치 |

신호별 최대 절대 차이를 참조 신호의 최대 절댓값으로 나눴다. 0에 가까운 값은 절대 오차로 검사했다. 입구 절대압 3 MPa를 양쪽 결과에서 뺀 압력 상승도 비교했으며 최대 상대 오차는 5.88×10⁻¹⁰ 미만이다. 12·13번은 유량 0.6 kg/s일 때 공칭 압력 손실이 300 kPa인 저항을 설치했다. 저항식과 압력 상승의 차이가 10⁻⁵ Pa 미만인지 별도로 확인했다.

```sh
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/centrifugal_pump_il.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/centrifugal_pump_tl.toml
julia --project=. benchmarks/lib_fluid_systems/bench_centrifugal.jl
```

## 명세와 다른 점

해석 곡선과 기본 물성을 검증했다. 표로 주는 곡선과 공동 현상은 검증하지 않았다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 열액체의 출력 순서가 잘못됨 | 모델 출력 포트를 번호순으로 만들지 않았다 | 포트를 순서대로 추가하고 참조 파일을 다시 만들었다 | 해결 |
| 저장조 두 개의 압력을 직접 고정한 탐색 회로가 초기 시각에 멈춤 | 두 경계에서 압력차가 강제되는 회로가 극소 시간 간격을 반복했다 | 해당 시험은 중단했다. 직렬 저항과 속도 변화를 넣은 부하 회로에서 별도로 검증했다 | 우회 |

## 질문

없음
