# 506c 기체·습공기·2상 유체 압축기 보고서

## 구현한 것

[Compressor (G)](https://www.mathworks.com/help/hydro/ref/compressorg.html), [(MA)](https://www.mathworks.com/help/hydro/ref/compressorma.html), [(2P)](https://www.mathworks.com/help/hydro/ref/compressor2p.html)의 운전점과 축 토크를 순수 Julia로 계산한다. 입구 상태로 회전수와 질량 유량을 보정하고, 해석식의 속도선 또는 보정 회전수와 β에 따른 압력비·유량·효율 표에서 운전점을 구한다. 해석식에는 일정 효율과 최대 효율점 주위의 등효율 곡선이 있다. 표는 같은 회전수에서 압력비의 구간을 찾아 동일한 비율로 두 출력을 보간한다. 세 유체의 등엔트로피 상태 계산과 포트 대류는 506a와 공유한다.

## 테스트 결과

`simscape_lib_fluid_systems_compressors()`로 이 PC의 MATLAB R2026a에서 각 회로를 실행했다. 각 유체 48회로의 101시점에서 질량·에너지 유량, 토크, 온도, 습공기의 수증기 유량을 대조했다. 36~48번에서는 서지 여유도 확인했다. 밀집·희소 솔버에서 전체 신호의 최대 상대 오차는 6.20×10⁻¹⁰ 이내였다. 영 신호의 절대오차와 축 토크·각속도·기계 효율로 계산한 동력도 검사했다.

| 검사 | 결과 |
|---|---:|
| 단위 검사 | 315/315 |
| Simscape 비교 | 4,686/4,686 |
| CLI 예제 | 3/3 |
| 참조 CSV 재생성 | 144개 SHA-256 일치 |

1~18번은 압력비, 19~26번은 보정 속도, 27~32번은 고정 효율을 바꾸며 33~35번은 형상 계수·기준 상태·단면적·습도를 조정한다. 46~47번은 초크 한계에서 유량과 효율을 고정한다. 48번은 회전수를 1 Hz로 ±3% 변화시킨다. 기체 1번의 입구 유량은 32.68186632 kg/s, 토크는 4207.17903 N·m, 출구 온도는 416.81740024 K다.

```sh
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/compressor_g.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/compressor_ma.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/compressor_2p.toml
julia --project=. benchmarks/lib_fluid_systems/bench_compressors.jl
```

## 명세와 다른 점

양의 회전수·질량 유량과 압력비 1 이상에서만 쓴다. 구동축 정지·역류·실제 서지 과도현상, 실제 기체 물성, 응축·물방울 및 미량 기체는 미검증이다. 2상 유체는 물의 증기 구간만 검사했다. 표는 압력비가 β에 따라 증가해야 한다. 속도 표 밖과 최고 압력비 위는 거부한다. 기본 서지 여유는 마지막 열에서 계산한다. 비교한 R2026a 표에서는 끝에서 두 번째 열과 일치해 `surge_line = "simscape_r2026a"`로 분리했다. 다른 표에 대한 일반성은 미확인이다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 초기 역류 해 | 기본 초기 조건의 일부 R2026a 회로가 역류 해를 선택하거나 초기화에 실패했다. 기체 6번은 약 −619 kg/s, 습공기 13번은 약 −708 kg/s였다. | 해당 회로에만 [낮은 우선순위의 초기 추정](https://www.mathworks.com/help/simscape/ref/simscape.op.target.html)을 두고 전 시점 유량이 양수인지 확인했다. 45번의 2상 유체는 초기 설정에서 역류해 속도비 1.10, 압력비 2.55로 범위를 제한했다. | 전진 운전 검증 |
| Julia 초기화 | 첫 반복의 압력비와 회전수 보정이 수천 kg/s의 역방향 추정값을 만들었다. 부품 한 곳에만 유량 제한을 걸어도 수렴하지 않았다. | 정지 상태의 초기 반복에서 설계 유량을 회로 전체 질량 수지에 사용한다. 그다음부터 유량과 온도 등을 동시에 풀고, 정지·역류 해를 거부한다. | 해결 |

## 질문

없음
