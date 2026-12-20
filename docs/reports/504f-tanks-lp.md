# 504f 저압 탱크의 수두와 체적 변화 보고서

## 구현한 것

`tanks_lp.jl`에서 [고정 수두 탱크](https://www.mathworks.com/help/hydro/ref/constantheadtank.html)와 일반 저압 탱크를 구현했다. 수면 압력에 수두와 접속관 손실을 더하고, 한 포트의 체적 유량을 적분해 잔량을 출력한다. 일반 탱크에는 일정 단면적 또는 체적·수위 표를 쓰고, 표 밖은 선형 연장과 끝값 고정을 지원한다.

## 테스트 결과

`simscape_lib_fluid_systems_tanks_lp()`로 이 PC의 MATLAB R2026a에서 각 회로를 실행했다. 62회로에서 양방향 유량, 무유량, 유체 밀도와 점도, 가압, 중력, 연결 저항과 관경, 표 구간, 최저 수두와 외삽을 바꿨다. 6개 압력 구동 조건에서는 직렬 저항, 나머지에서는 유입 체적 적분을 따로 확인했다.

| 검사 | 결과 |
|---|---:|
| 수위 표, 수두, 질량 수지와 야코비안 | 138/138 |
| 밀집·희소 회로 비교 | 1,246/1,246 |
| CLI 예제 | 2/2 |
| 참조 CSV 재생성 | 62개 SHA-256 일치 |

최대 상대 오차는 44번의 체적에서 3.69×10⁻¹⁰ 미만이다. 수위가 최소 1 mm보다 낮아지면 수두에만 하한을 적용한다. 고정 수두 모델에서 0.001 m³/s를 1초간 넣으면 잔량은 0.2에서 0.201 m³로 늘지만 압력은 일정했다.

```sh
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/constant_head_tank_lp.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/tank_lp.toml
julia --project=. benchmarks/lib_fluid_systems/bench_tanks_lp.jl
```

## 명세와 다른 점

접속 포트 한 개와 체적 신호 한 개를 지원한다. 비선형 보간, 수위 경고와 탱크의 기체 열역학은 제외한다. 고유량 강제 시험에서만 절대압 검사를 끄고 R2026a의 음의 압력을 대조했다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 49·51·52번에서 최소 절대압이 음수 | 강제 유량에 따른 연결관 손실이 수면 압력과 수두의 합보다 크다 | 기본 모드에서 오류가 발생하는지 확인하고 명시적인 pressure_check=none에서만 비교한다 | 분리 |

## 질문

없음
