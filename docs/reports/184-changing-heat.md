# 184. 온도와 열을 시간에 따라 바꾸기

쓰는 법: `docs/screen.md` "온도와 열을 시간에 따라 바꾸기". 예: `examples/heat3d/plate_hole_on_off.toml`.

## 목표와 합격 기준

- `heat3d_transient`의 정해진 온도, 주위 온도, 들어오는 열, 발열을 시간의 표나 사인파로 바꾼다.
- 화면에서 표를 적고, 붙여 넣고, 되풀이한다.
- 짧게 켜졌다 꺼지는 열도 자동 시간 간격이 놓치지 않는다.
- CalculiX와 0.05 K 안에서 같다.

## 구현한 것

- `packages/NuriCore/src/time_signals.jl`: 시간의 표와 사인파. `NuriFlow3D`에 있던 것을 옮겼다. 표는 같은 시각을 두 번 적어 갑자기 바뀌는 값을 나타낸다 (`jumps`). 유동의 포트는 이런 표를 받지 않는다.
- 케이스의 `time_profile`: 온도 (`temperature`, `ambient`)는 `values` (K)로 바꾸고, 열 (`flux`, `volumetric`)은 `factors`를 곱한다. 사인파는 `frequency_hz`, `amplitude`, `mean`이다.
- `packages/NuriHeat3D/src/time_values.jl`: 조건의 값 (`TimedValue`)과 시각마다의 하중 (`load_in_time`). 하중은 조건마다 한 번만 조립하고 시각마다 배수를 곱한다.
- 자동 시간 간격 (`time_stepping.jl`):
  - 가장 짧은 변화의 절반보다 길지 않은 간격에서 시작한다.
  - 표의 시각이 모두 단계의 끝에 오는 단계 수를 고른다 (50~200단계의 배수). 아래 예제에서 800단계가 432단계로 줄었다.
  - 가장 뜨거운 시각과 가장 찬 시각을 꼭 남긴다.
  - 직접 정한 간격이 변화보다 길면 알리고 판정하지 않는다 (`misses_change`).
- 화면: 표 (`web/time_table.js`), 표의 계산 (`web/time_profile.js`), 열 조건 카드의 "시간에 따라 바꾸기".

## 결과

구멍 뚫린 알루미늄 판. 구멍 벽의 온도가 0, 5, 15, 20, 30 s에 300, 400, 400, 320, 320 K이고, 주위 온도가 30 s 동안 300 K에서 330 K로 오른다. 점 4개, 시각 3개에서 CalculiX와 견준 가장 큰 차이 (벤치마크 H8):

| 요소 수 | 가장 큰 차이 (K) | 관측 차수 |
|---|---|---|
| 2,428 | 0.361 | |
| 12,080 | 0.133 | 1.43 |
| 64,744 | 0.043 | 1.62 |

- 양쪽 온도가 사인파로 흔들리는 판: 이론과 0.5 K 안 (진폭 50 K).
- 600초 가운데 10초만 열을 준 판: 남은 열이 이론과 0.2% 안, 표면의 가장 높은 온도가 이론과 3% 안.
- 화면에서 만들고 푼 판: CalculiX와 0.04 °C 안.

## 한계

- 열전달 계수 `h`는 시간에 따라 바뀌지 않는다.
- 화면은 표만 고친다. 사인파는 케이스 파일에서 정한다.
- 표의 시각이 200단계 안에서 단계의 끝에 맞지 않으면 50단계에서 시작한다. 그때는 갑자기 바뀌는 열의 오차가 천천히 줄어 간격이 더 짧아진다.

## 시험

- `packages/NuriCore/test/time_signals.jl`
- `packages/NuriHeat3D/test/time_values_test.jl`
- `packages/NuriScreen/test/browser/heat_change_check.js`
- `benchmarks/bench_heat3d.jl` H8
