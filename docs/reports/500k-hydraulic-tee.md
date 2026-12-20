# 500k 구형 유압 티 보고서

## 구현한 것

`hydraulic_tee.jl`에 [구형 유압 티](https://www.mathworks.com/help/hydro/ref/tjunction.html)를 추가했다. 주관 A·B와 분기관 A1을 잇는 세 쌍의 국부 저항에 여섯 방향의 계수를 적용한다. 주관 유량은 주관 지름, 분기로 드나드는 두 경로에는 분기관 지름을 쓴다. `hydraulic_fittings.jl`에서 두 포트 유량 계산을 분리해 공유한다.

## 테스트 결과

`simscape_lib_fluid_systems_hydraulic_tee()`로 이 PC의 MATLAB R2026a에서 각 회로를 실행했다. 각 포트에 압력원과 독립 유량계를 연결했다. 16개 회로의 각 101시점에서 체적 유량과 질량 유량을 확인했다. 세 포트의 압력 순열 6개, 동압, 주관과 분기관의 지름 차이, 비대칭 손실과 영점 반전, 압력비·임계 레이놀즈 수를 포함한다.

| 검사 | 결과 |
|---|---:|
| 단위 검사와 압력 야코비안 차분 | 147/147 |
| 공통식 분리 후 구형 이음 5종 단위 검사 | 467/467 |
| 두 해법의 Simscape 비교 | 492/492 |
| CLI 예제 | 1/1 |
| 참조 CSV 재생성 | 16개 SHA-256 일치 |

신호별 최대 절댓값으로 나눈 최대 오차는 1.97×10⁻⁹ 미만이다. 세 유입량의 합은 두 도구 모두 10⁻¹² m³/s, 10⁻¹⁰ kg/s 미만이었다. 같은 압력인 세 포트의 체적·질량 유량은 10⁻¹² 미만이다.

```sh
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/t_junction_h.toml
julia --project=. benchmarks/lib_fluid_systems/bench_hydraulic_tee.jl
```

## 명세와 다른 점

구형 Hydraulics의 세 경로 저항식이다. IL, TL, MA의 유동 분기 모델은 별개다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 12번째 회로에서 ode15s가 60초 제한을 넘김 | 20~50 Pa 진폭을 2 MPa 바이어스에 더하는 조건에서 완주하지 못했다 | 중간 결과는 폐기했다. ode14x 0.01초 간격으로 16개 모두 다시 계산했다. ode4와 16개를 교차 확인했고 ode15s로 끝난 11개와의 최대 정규화 차이도 2×10⁻¹⁶ 미만이었다 | 해결 |

## 질문

없음
