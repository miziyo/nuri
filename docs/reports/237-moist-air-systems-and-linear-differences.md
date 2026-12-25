# 237 보고서: 수전해, 냉난방, 항공기 공조, 연료 전지 예제와 적분기 야코비안의 차분

명세 파일은 없다. 223, 228, 235, 236에 이은 일이다. 예제마다의 상태는 `docs/simscape-examples.md`에 있다.

## 구현한 것

- **야코비안을 차분하는 동안 회로를 선형으로 바꾸어 풀기** (`packages/NuriNetwork/src/linearized_solve.jl`):
  적분기는 상태를 조금 바꾸어 야코비안을 구한다. 1e5 Pa에서는 약 1e-3 Pa를 바꾼다. 두 체적의 압력 차가 이보다 작으면 흐름의 방향이
  뒤집혀 기울기가 틀리고, 걸음이 매우 작아진다. 이제 차분하는 동안에는 회로 식을 기준점에서 선형으로 바꾸어 푼다.
  수전해 예제는 이것으로 풀린다. 다른 블록은 `start_block_linearization!`과 `finish_block_linearization!`을 정의하면 같은 방법을 쓴다.
- **회로와 신호를 함께 풀기** (`SignalPorts`, `packages/NuriNetwork/src/signal_ports.jl`): 신호를 회로망의 마디로 둔다.
  케이스의 `[[block]]`에 `input_nodes`와 `output_nodes`를 적으면 그 마디의 값이 블록의 입력과 출력이다.
  센서와 원천을 도는 대수 고리를 회로망의 Newton 반복이 한 번에 푼다.
- **상태만으로 정해지는 출력** (`state_only_outputs`, `packages/NuriSystem/src/execution_order.jl`): 출력 하나가 입력에 바로 의존해도
  다른 출력은 상태만으로 정해질 수 있다. 그런 출력은 대수 고리를 끊는다. 고리의 야코비안도 다시 쓴다.
- **시작 모드 정하기** (`settle_start_modes!`, `packages/NuriSystem/src/simulate_events.jl`): 표와 회로가 고리를 이루면 표의 칸을 고른 뒤
  입력이 바뀐다. 전에는 한 번만 골라서 틀린 칸의 식으로 시작할 수 있었다. 이제 출력이 더 바뀌지 않을 때까지 되풀이한다 (많아야 20번).
  **이것은 조용히 틀린 답을 주던 오류다.** 압축기 지도 예제에서 시작 압력이 3 % 틀렸다.
- **흩어진 점의 표** (`delaunay_tie_inside`): 네 점이 한 원 위에 있으면 삼각형을 나누는 방법이 둘이다. 전에는 점의 차례에 따라 결과가 달랐다.
  이제 2D에서는 점의 차례와 관계없이 같다. 3D 표는 그대로다.
- **Newton 반복의 끝** (`is_newton_stalled`): 20번 넘게 반복했고 모든 미지수의 보정량이 그 크기의 1.5e-8배 안이면 끝낸다.
  막힘 유동 근처에서 보정량이 5e-9 아래로 줄지 않는 회로가 있다 (연료 전지).
- **종속 상태가 없는 회로의 희소 LU** (`leave_dense_path!`): 한 번 조밀 풀이로 바꾼 회로가 다시 희소 풀이로 돌아간다.
- **습공기**: 원천의 포트 종류 `moist_air_mixture_source`, 고압 감압 밸브의 시작값 (700기압 수소 탱크).
- **예제 옮기기** (`benchmarks/simscape_examples/`): 자체 부품의 하위 부품에도 유체의 물성을 전한다. 블록에 적은 시작값의 우선순위를 따른다.
  상태가 아닌 시작값 (상대 습도)에 맞게 상태의 시작값을 푼다. 길이 액추에이터의 시작 길이, 무한히 먼 벽, 흩어진 점의 표의 단위를 옮긴다.

케이스 파일에는 새 키 (`input_nodes`, `output_nodes`)만 늘었다. 전에 쓰던 케이스 파일은 그대로 읽는다.

## 테스트 결과

- 예제 128개: 맞음 103, 다름 10, 못 풂 15 (전에는 97, 8, 23). 전에 맞던 97개는 모두 그대로 맞는다.
- NuriODE, NuriSystem, NuriNetwork (라이브러리 폴더 4개 포함), NuriDiagram, NuriMultibody의 시험과 정리 규칙을 모두 통과했다.
- 새 시험: `packages/NuriNetwork/test/linearized_solve.jl` (선형으로 바꾼 풀이), `packages/NuriNetwork/test/signal_ports.jl` (신호 마디),
  `packages/NuriNetwork/test/equation_component.jl` 6-4 (Newton 반복의 끝), `packages/NuriSystem/test/algebraic_loop.jl` (고리를 끊는 출력),
  `packages/NuriSystem/test/scattered_lookup_tables.jl` (점의 차례와 무관한 삼각형, 고리 안에서 시작하는 표).
  마지막 시험은 고치기 전의 코드에서 0.084 틀려 실패한다.

| 새로 풀린 예제 | 가장 큰 차이 | 걸린 시간 |
|---|---|---|
| `Solenoid` | 8.3e-6 | 30 s |
| `HydraulicFluidWarmingDueToLosses` | 4.6e-6 | 295 s |
| `ConfiguringAngleDependentBrakeIrregularity` | 5.2e-5 | 86 s |
| `VehicleHVACSystem` | 7.2e-5 | 107 s |
| `AircraftEnvironmentalControlSystem` | 5.2e-5 | 292 s |
| `PEMElectrolysisSystem` | 9.99e-5 | 264 s |
| `PEMFuelCellSystem` | 5.9e-3 (다름) | 2,625 s |
| `CompressorMapWithScatteredLookup` | 3.6e-2 (다름) | 54 s |

## 명세와 다른 점

없음 (명세 파일 없음).

## 읽을 때 주의할 점

- `CompressorMapWithScatteredLookup`은 끝까지 풀리지만 401점 가운데 40점이 다르다 (3.6e-2). 이 예제의 점은 직사각형을 이루고,
  Simscape는 칸마다 대각선을 다르게 고른다. 정답 값으로 알 수 있는 7칸 가운데 5칸은 Nuri의 규칙과 같고 2칸은 반대다.
  Simscape가 고르는 규칙을 찾지 못했다. 나머지 361점은 같다.
- `AircraftEnvironmentalControlSystem`은 상대 허용 오차 1e-9로 푼다. 기본값 1e-8에서는 차이가 2.3e-4다.
- `PEMElectrolysisSystem`의 차이 9.99e-5는 기준 1e-4의 바로 안쪽이다.
- `HydraulicFluidWarmingDueToLosses`는 시작 순간의 식에 답이 둘 있다. 회로에서 나온 신호를 회로 밖에서 따로 풀면 Simscape와 다른 답에서
  시작하고, 오류 없이 압력이 21 % 다르다. 변환기의 `JOINT_SIGNAL_EXAMPLES`에 적어 함께 푼다. 다른 케이스에서도 신호가 회로로 되돌아오면
  `input_nodes`와 `output_nodes`로 함께 푸는 것이 안전하다.
- `PEMFuelCellSystem`은 끝까지 풀리지만 44분 걸린다. 차이는 압축기 제어 신호의 2점에서 5.9e-3이다. 까닭을 아직 모른다.
- 느린 예제: 유압유 온도 상승 295 s, 항공기 공조 292 s, 수전해 264 s, 자동차 냉난방 107 s. 첫 번역 시간이 들어 있다.
  Simscape의 시간과는 아직 견주지 않았다.
- 야코비안 차분을 선형으로 바꾼 것은 모든 비선형 회로에 적용된다. 답을 정하는 식은 그대로이고 걸음의 수만 달라진다.

## 질문

없음.
