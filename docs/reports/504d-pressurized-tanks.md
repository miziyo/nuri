# 504d 기체 가압 탱크 보고서

## 구현한 것

[Tank (G-IL)](https://www.mathworks.com/help/hydro/ref/tankgil.html)과 [Tank (G-TL)](https://www.mathworks.com/help/hydro/ref/tankgtl.html)을 구현했다. 두 기체 포트와 1~6개 액체 포트를 지원한다. 기체·액체의 압력은 수면에서 같고 전체 용적이 일정하다. 전체 압력·기체 온도·액체 질량을 상태로 두고 열액체일 때 액체 온도를 추가한다. 두 상의 체적 변화가 같고 방향이 반대인 조건으로 압력 변화율을 소거해 구한다.

## 테스트 결과

`simscape_lib_fluid_systems_pressurized_tanks()`로 이 PC의 MATLAB R2026a에서 각 회로를 실행했다. 두 분야에서 각각 10개 회로를 0~1초의 101시점에서 비교했다. 신호별 최대 절대 차이를 기준 신호의 최대 절댓값으로 나눠 1e-7과 비교했다. 무유량 시험에서 액체 질량 유량에는 절대 허용치 1e-12 kg/s를 적용했다.

| 검사 | 결과 |
|---|---:|
| 단위 검사 | 756/756 |
| Simscape와 물리량 비교 | 301/301 |
| G-IL 최대 정규화 오차 | 4.02e-9 미만 |
| G-TL 최대 정규화 오차 | 2.03e-9 미만 |
| CLI | 2/2 |

기체 포트 밀폐, 기체 저장조와 저항 연결, 압력 구동과 유량 반전, 양쪽 열 포트의 열원, 비선형 수위 표, 열액체 1.5 mm 잔량을 비교했다. 초기 기체 공간 0.4 L 시험에서 압력은 250 kPa에서 최대 333.917 kPa(G-IL), 320.051 kPa(G-TL)로 올랐다.

단위 검사에서는 원래의 기체 질량 보존식에서 체적 변화율을 복원한 뒤 각 상의 에너지식과 액체 질량식에 독립적으로 대입했다. 열액체 포트의 대류와 열 조립은 504c와 공유한다.

```sh
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/tank_g_il.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/tank_g_tl.toml
julia --project=. benchmarks/lib_fluid_systems/bench_pressurized_tanks.jl
```

## 명세와 다른 점

완전 기체, 양의 기체 및 액체 체적, 잠긴 액체 입구를 대상으로 한다. 액체 포트 한 개와 두 개는 Simscape와 비교했고 3~6개는 단위 검사로 확인했다. 실제 기체, 완전 배수, 두 상 사이의 물질 전달은 검증하지 않았다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 수면 위의 액체 입구로 시작한 진단 회로 4개가 초기화 중 중단됨 | 가압 탱크에서 액체 입구가 잠겨야 한다. | 가압 탱크는 수위가 입구 이하일 때를 오류로 처리한다. 성공한 20개와 별도로 검사했다. | 확인 |

## 질문

없음
