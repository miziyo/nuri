# 506a 기체·습공기·2상 유체 터빈 보고서

## 구현한 것

[Turbine (G)](https://www.mathworks.com/help/hydro/ref/turbineg.html), [Turbine (MA)](https://www.mathworks.com/help/hydro/ref/turbinema.html), [Turbine (2P)](https://www.mathworks.com/help/hydro/ref/turbine2p.html)를 각각 `TurbineG`, `TurbineMA`, `Turbine2P`로 등록했다. 압력비와 공칭 보정 유량을 쓰는 해석식 또는 독립된 유량·효율의 1차원 표를 선택한다. 가변 노즐의 개도는 지정 범위로 제한한다. 입구와 이상 출구의 운동에너지를 포함하고, 포트에서 대류로 섞이는 온도와 터빈 내부의 입구 상태를 구별한다. 습공기의 비습도·비열비 보정과 2상 유체의 비엔트로피 표를 사용한다.

## 테스트 결과

`simscape_lib_fluid_systems_turbines()`로 이 PC의 MATLAB R2026a에서 각 회로를 실행했다. 유체별 53회로에서 각 0~1초 101시점의 두 포트 질량·에너지 유량, 축 토크, 양쪽 온도와 습공기 수증기 유량을 비교했다. 조밀·희소 솔버의 최대 신호별 상대 오차는 4.31×10⁻¹¹ 이내였다. 영 신호에는 절대 허용오차를 적용했다.

| 검사 | 결과 |
|---|---:|
| 단위 검사 | 251/251 |
| Simscape 비교 | 4,452/4,452 |
| CLI 예제 | 3/3 |
| 참조 CSV 재생성 | 159개 SHA-256 일치 |

일반 사용에는 기본 모드 `checked`를 쓴다. 역류·역회전 또는 유량이 있는데 축이 멎은 조건은 진단한다. R2026a에서 G 25번(−80 rad/s)은 −1.400×10¹¹ N·m, G 26번(정지)은 −9.160×10⁷ N·m가 나왔다. 이 구간은 양의 회전 속도 근사로 인한 비교용 결과이며 `model="simscape_r2026a"`로만 재현했다. 수치가 맞아도 물리적 작동 범위를 뜻하지 않는다.

```sh
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/turbine_g.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/turbine_ma.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/turbine_2p.toml
julia --project=. benchmarks/lib_fluid_systems/bench_turbines.jl
```

## 명세와 다른 점

압력비·보정 회전수 2차원 표, 미량 기체·응축수 및 임의 유체 물성은 이번 검사에서 다루지 않았다. 2상 물성은 물 표의 주로 과열 증기 영역에서 검증했다. 압력비 표 끝을 넘는 유량은 R2026a에서 마지막 두 점의 기울기로 변한다. 성능표 범위 바깥의 실제 초크 유량을 예측한다고 볼 수 없다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 7회로의 계산 중단 | 기본 ode15s의 최소 스텝 문제 또는 불완전한 출력 | 해당 압력비 주변과 표·노즐·변속 시험에 ode23t를 사용하고 전 시점을 다시 생성했다. | 해결 |
| 역류에서 표와 차이 | 역방향의 격자 간격은 압력비의 역수로 바뀐다. | 역수 격자에서 유량·효율을 각각 보간했다. R2026a의 G 표 시험 압력비 0.99에서 초기화가 실패해 0.97과 0.8을 대조했다. | 0.99 표는 미검증 |
| 역회전 토크 과대 | 회전 속도 1 rpm 폭의 양의 근사 | 동력·회전 방향을 확인하고 기본 모드에서 진단한다. | 비교 모드 분리 |

## 질문

없음
