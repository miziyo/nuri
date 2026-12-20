# 503c 열액체 고정·가변 용량 펌프와 모터 보고서

## 구현한 것

`tl_displacement_machines.jl`에 회전축, 두 포트의 질량·에너지와 가변 용량 입력을 연결했다. 공칭 효율로 누설과 마찰을 정하고, 각 포트에서 구한 밀도의 평균과 동점도의 평균을 곱해 현재 점도를 구한다. 유체에 전달하는 동력에는 실제 체적 유량과 압력차를 쓴다. 같은 이름의 단위 시험, 아래 예제 4개, `bench_tl_machines.jl`과 Simscape 회로를 추가했다.

[고정 용량 펌프](https://www.mathworks.com/help/hydro/ref/fixeddisplacementpumptl.html), [고정 용량 모터](https://www.mathworks.com/help/hydro/ref/fixeddisplacementmotortl.html), [가변 용량 펌프](https://www.mathworks.com/help/hydro/ref/variabledisplacementpumptl.html), [가변 용량 모터](https://www.mathworks.com/help/hydro/ref/variabledisplacementmotortl.html)의 해석 모델을 참고했다.

## 테스트 결과

`simscape_lib_fluid_systems_tl_machines()`로 이 PC의 MATLAB R2026a에서 각 회로를 실행했다. 블록당 8개 회로에서 각 101시점의 두 질량 유량, 두 에너지 유량, 축 토크, 두 온도를 대조했다. 누설만 남는 정지 상태, 역회전, 압력차 반전, 용량 반전, 무부하 토크, 포트 면적 변경을 포함한다.

| 검사 | 결과 |
|---|---:|
| 단위 검사 | 592/592 |
| Simscape와의 대조 및 회로 검사 | 434/434 |
| CLI 예제 | 4/4 |
| 32개 참조 CSV 재생성 | 32개 일치 |

오차는 신호별 최대 절대 차이를 참조 신호의 최대 절댓값으로 나눈 값이다. 0에 가까운 신호는 절대 오차로 검사했다. 최대 상대 오차는 3.05×10⁻¹¹ 미만이다. 7번 회로는 밀집·희소 해법, 100·200·500·1000구간, 시간순·역순으로 64번 더 풀어 공통 시점의 해를 확인했다.

```sh
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/fixed_pump_tl.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/fixed_motor_tl.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/variable_pump_tl.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/variable_motor_tl.toml
julia --project=. benchmarks/lib_fluid_systems/bench_tl_machines.jl
```

## 명세와 다른 점

기본 열액체, 해석 손실에 한정했다. 표와 외부 손실 입력은 남았다. 7번 모터는 A 쪽이 311 K, B 쪽이 351 K다. 두 온도를 바꾼 추가 모터 실험은 아래 별도 한계가 있어 32개 표준 회로에 포함하지 않았다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 온도차가 클 때 누설량 편차 | 두 점도를 먼저 곱해 평균하면 결과가 달라진다 | 밀도와 동점도를 각각 평균한 뒤 곱했다 | 해결 |
| 유량 반전 부근에서 온도 보정이 지나치게 큼 | 한 번의 뉴턴 보정으로 유입 방향이 바뀐다 | 영점에서 단계를 나누고 큰 온도 보정에는 현재 온도로 유량을 예측했다 | 해결 |
| 모터 A가 351 K인 추가 역류 시험 | 온도에 따른 누설량 변화로 초기값과 이력에 따라 흐름 방향이 달라질 수 있다 | 일반 실행에서는 일부 시점에 미수렴 또는 다른 해가 나타난다. 별도 검증 대상으로 남긴다 | 결정 대기 |

## 질문

없음
