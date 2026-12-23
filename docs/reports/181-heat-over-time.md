# 181. 시간에 따라 변하는 온도를 화면에서 풀기

쓰는 법: `docs/screen.md` "시간에 따라 변하는 온도".

## 목표와 합격 기준

- 화면만으로 처음 온도와 푸는 시간을 정하고, 풀고, 시간마다의 온도를 보고, 판정한다.
- 시간 간격은 툴이 정하고 오차를 알린다.
- CalculiX와 1 °C 안에서 같다.

## 구현한 것

- `packages/NuriHeat3D/src/time_stepping.jl`: 50단계에서 시작해, 간격을 반으로 줄여도 온도가 온도 범위의 1%보다 적게 바뀔 때까지 줄인다. 1600단계까지 줄인다. 사용자가 간격을 정하면 두 배로도 한 번 풀어서 변화를 잰다.
- `coarser_temperature_change`가 비정상 해석도 칸의 크기를 두 배로 해서 다시 풀어 견준다.
- 결과: 남긴 시각마다의 표면과 안쪽의 온도, 가장 높은 온도와 낮은 온도의 시간 변화, 전체 시간에서 가장 높은 온도와 그 시각. `result_probe`가 점마다 시간 변화 (`history`)를 준다.
- 화면: 시각 막대, 움직이기, 온도 변화 그래프 (`web/time_curves.js`).

## 바뀐 뜻

- `heat3d_transient`의 `max_temperature`와 `min_temperature`는 전체 시간의 값이다. 앞에서는 끝 시각의 값이었다. 끝 시각의 값은 `end_max_temperature`와 `end_min_temperature`다.
- `[time] save_every`를 적지 않으면 50개까지만 남긴다. 앞에서는 모든 단계를 남겼다.

## 결과

| 비교 | 가장 큰 차이 |
|---|---|
| 데우는 구멍 뚫린 판, CalculiX, 자리 4곳, 10, 20, 30초 | 0.02 °C (온도 범위 100 °C) |
| 양쪽을 갑자기 데운 강철 판, 해석해, 자동 간격 (100단계), 12초부터 | 0.11 °C (온도 범위 80 °C) |

## 한계

- 온도가 갑자기 바뀐 바로 뒤에는 오차가 크다. 위의 강철 판은 2.4초 (전체의 2%)에 1.9 °C 다르다. 그래서 처음 10%의 시간은 믿을 근거에서 견주지 않는다.
- 갑자기 데운 면 옆에서 온도가 처음 온도보다 조금 (온도 범위의 0.5% 안) 낮게 나올 수 있다.
- 조건의 값은 시간에 따라 바뀌지 않는다. 작은 특징 지우기는 화면에서 정상 열전도에만 있다.

## 시험

- `packages/NuriHeat3D/test/time_stepping_test.jl`
- `packages/NuriOperations/test/result_view_tests.jl` ("시간에 따라 변하는 온도")
- `packages/NuriScreen/test/browser/heat_time_check.js`
