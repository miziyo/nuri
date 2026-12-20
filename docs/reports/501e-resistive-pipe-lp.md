# 501e 저압 저항관 2종 보고서

## 구현한 것

`resistive_pipe_lp.jl`에 [고정 높이](https://www.mathworks.com/help/hydro/ref/resistivepipelp.html) 및 [가변 높이](https://www.mathworks.com/help/hydro/ref/resistivepipelpwithvariableelevation.html) 저압 저항관을 추가했다. A→B의 유효 차압은 p_A − p_B − ρ g (z_B − z_A)다. `HydraulicResistiveTube`와 동일한 마찰식을 사용한다. 층류는 닫힌 식으로, 천이와 난류에서는 유량 구간을 넓힌 뒤 Newton 법과 이분법으로 푼다.

## 테스트 결과

`simscape_lib_fluid_systems_resistive_pipe_lp()`로 이 PC의 MATLAB R2026a에서 각 회로를 실행했다. 32개 회로의 각 101시점에서 유량과 질량 유량을 검사했다. 정방향·역방향, 수두만 작용하는 조건, 두 높이의 1 Hz·2 Hz 입력, 0.5 Pa 차압, 비원형 관, 길이·거칠기·천이 레이놀즈 수·중력 가속도 변경을 포함한다.

| 검사 | 결과 |
|---|---:|
| 단위·역함수·압력 미분 검사 | 200/200 |
| 밀집·희소 해법 Simscape 비교 | 454/454 |
| CLI 예제 | 2/2 |
| 참조 CSV 재생성 | 32개 SHA-256 일치 |

유량 신호별 최대 절댓값으로 나눈 최대 오차는 3.18×10⁻¹⁰ 미만이다. 압력과 수두가 같으면 영 유량이고 두 높이를 100 m만큼 함께 바꿔도 유량과 야코비안이 같았다.

```sh
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/resistive_pipe_lp.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/variable_elevation_resistive_pipe_lp.toml
julia --project=. benchmarks/lib_fluid_systems/bench_resistive_pipe_lp.jl
```

## 명세와 다른 점

관성과 저장을 제외한 정상 마찰 모델이다. 천이 구간에서 두 경계 마찰 계수를 직선으로 이은 문서 식은 R2026a 실행값과 달랐다. 기존 관의 3차 가중치로 층류와 난류 압력 손실을 연결했다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 가변 높이 모델의 초기 연결이 거부됨 | 첫 번째 좌우 커넥터는 높이 신호다 | 유압 포트 L2와 R2에 연결하고 두 높이를 독립적으로 가진했다 | 해결 |
| 비원형 관 천이 구간에서 차압이 다름 | 변경 조건 15의 한 시점에 직선 보간으로 역산한 49,925.83 Pa와 기준 유량의 유효 차압 41,625.33 Pa가 달랐다 | 기존 3차 이음으로 41,625.33 Pa를 재현하고 천이 전후의 기울기와 유량을 검사했다 | 해결 |

## 질문

없음
