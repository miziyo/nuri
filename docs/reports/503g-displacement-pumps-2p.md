# 503g 2상 유체 고정·가변 용량 펌프 보고서

## 구현한 것

`two_phase_displacement_pumps.jl`에 [고정 용량 펌프](https://www.mathworks.com/help/hydro/ref/fixeddisplacementpump2p.html)와 [가변 용량 펌프](https://www.mathworks.com/help/hydro/ref/variabledisplacementpump2p.html)의 해석식 손실 모델을 추가했다. 503f의 2상 펌프 포트에 압력·점도에 따른 누설과 압력·속도에 따른 마찰을 결합했다. 두 방향의 입구·출구 물성을 별도로 구하고 영유량 부근에서 연속적으로 전환한다. 가변 펌프의 실제 용량은 m³/rad로 입력한다.

## 테스트 결과

`simscape_lib_fluid_systems_displacement_pumps_2p()`로 이 PC의 MATLAB R2026a에서 각 회로를 실행했다. 두 형식에 각각 10개씩 20개 회로를 구성했다. 회로당 101시점에서 양 포트의 질량 유량·에너지 유량·온도·내부 에너지와 축 토크를 대조했다. 정·역회전, 영속도에서의 누설, 무유량 열전달, 온도·면적·공칭 조건 변경과 실제 용량의 부호 반전을 포함했다.

| 검사 | 결과 |
|---|---:|
| 단위 검사 및 야코비안 차분 대조 | 382/382 |
| Simscape 비교 및 회로 검사 | 622/622 |
| CLI 예제 | 2/2 |
| 20개 참조 CSV 재생성 | 20개 SHA-256 일치 |

밀집·희소 해법을 모두 적용했다. 신호별 최대 절대 차이를 기준 신호의 최대 절댓값으로 나눈 오차는 최대 5.55×10⁻¹³ 미만이었다. 영 신호는 절대 오차로 확인했다. 7번 회로는 1초를 100·200·500·1,000구간으로 나누고 시간순과 역순으로 직전 해에서 다시 풀었다. 각 시점을 별도로 초기화하는 검사도 1,001시점씩 네 조합으로 수행했다. 이 검사는 대수 회로의 풀이 순서에 따른 차이를 확인하며 시간 적분의 수렴 차수를 나타내지 않는다.

```sh
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/fixed_pump_2p.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/variable_pump_2p.toml
julia --project=. benchmarks/lib_fluid_systems/bench_displacement_pumps_2p.jl
```

## 명세와 다른 점

과냉수와 해석식 손실에 한정한다. 기상 유입과 공동 현상, 효율·손실 표 및 외부 손실 신호는 검증하지 않았다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 가변 펌프 연결 실패 | 용량 신호 포트가 추가되면 보존 포트 순서가 달라진다 | 가변 형식의 포트 지정을 분리하고 축·유체 신호의 부호를 대조했다 | 해결 |
| 유량 반전 부근에서 일부 시점의 Newton 반복 실패 | 포화선의 초기값과 큰 에너지 보정으로 누설 기울기가 급격히 변했다 | 액체 표 중간에서 시작하고 내부 에너지 보정 폭을 줄였다. 유량이 0을 넘을 때 다시 선형화하고 큰 엔탈피 보정이 필요할 때 물성 고정 예측을 쓴다. 원래 잔차와 허용오차로 다시 풀었다 | 해결 |

## 질문

없음
