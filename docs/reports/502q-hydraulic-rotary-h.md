# 502q 구형 유압 회전 작동기의 압축성·누설과 초기 토크 보고서

## 구현한 것

`hydraulic_rotary_h.jl`에 [단동](https://www.mathworks.com/help/hydro/ref/singleactingrotaryactuator.html)과 [복동](https://www.mathworks.com/help/hydro/ref/doubleactingrotaryactuator.html)을 추가했다. 기존 회전 유압 변환기, 회전 끝단, 고정 하우징을 연결한다. 단동은 게이지 압력에 비례해 외부로 누설되고 복동은 두 챔버 압력차에 비례해 A에서 B로 누설된다. 양쪽 챔버가 축에 가하는 토크의 합은 ε D (p_A − p_B)다.

## 테스트 결과

`simscape_lib_fluid_systems_hydraulic_rotary_h()`로 이 PC의 MATLAB R2026a에서 각 회로를 실행했다. 각 20개 회로에 초기 각도, 회전 방향, 끝단 접촉, 압축성, 공기 혼입과 누설을 적용했다. 복동 21번은 1번과 동일한 회로를 0.1 ms 간격으로 10 ms까지 다시 기록한다. 나머지 회로는 10 ms 간격의 1초 기록이다. 두 유량과 축 토크를 밀집·희소 해법으로 각각 대조했다.

| 검사 | 결과 |
|---|---:|
| 단위 검사와 누설 동력 수지 | 218/218 |
| 밀집·희소 해법 Simscape 비교 | 726/726 |
| CLI 예제 | 2/2 |
| 참조 CSV 재생성 | 41개 SHA-256 일치 |

상대 기준을 적용한 신호의 최대 오차는 3.79×10⁻⁹ 미만이었다. 복동 1번과 21번은 같은 1 MPa 공급 압력에서 양쪽 유체실의 초기 체적이 다르다. 공급 저항이 같아도 순간 압력이 달라지므로 정지한 축에 토크가 발생한다. 21번은 Julia와 R2026a 모두 0.2 ms 표본에서 최솟값을 보였다. Simscape 측정값은 −18.49912 N·m다. 토크의 최대 상대 오차는 1.29×10⁻⁹ 미만이었다.

```sh
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/single_acting_rotary_actuator_h.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/double_acting_rotary_actuator_h.toml
julia --project=. benchmarks/lib_fluid_systems/bench_hydraulic_rotary_h.jl
```

## 명세와 다른 점

고정된 하우징과 부드러운 끝단을 시험했다. 센서로 잰 반력의 부호는 작동기가 축에 가하는 토크와 반대다. 0.2 ms는 관측한 표본의 시각이며 연속시간의 정확한 극값 시각을 뜻하지 않는다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 복동 1번 토크의 최대 상대 오차 0.827 | 10 ms 간격으로는 시작 과도 구간을 놓쳐 기준 최대 절댓값이 6.33×10⁻⁹ N·m였다 | 기존 표본과 오차 양쪽에 절대 기준 10⁻⁸ N·m를 적용했다. 절대 차이는 5.25×10⁻⁹ N·m 이내다. 같은 조건의 21번 고해상도 신호에서 원래 상대 기준 10⁻⁷을 별도로 확인했다 | 해결 |

## 질문

없음
