# 236 보고서: 입력이 갑자기 바뀌는 회로, 나눈 회로, Simscape 예제 5개 더 풀기

명세 파일은 없다. 223, 228, 235에 이은 일이다. 예제마다의 상태는 `docs/simscape-examples.md`에 있다.

## 구현한 것

- **입력이 한순간에 크게 바뀔 때의 풀이** (`follow_inputs!`, `packages/NuriNetwork/src/sparse_algebraic_solve.jl`):
  밸브 면적이 한순간에 바뀌면 앞 순간의 답에서 시작한 Newton 반복이 수렴하지 않을 수 있다. 이때 마지막으로 푼 입력과 상태에서
  새 값까지를 작은 구간으로 나누고, 구간마다 푼 답을 다음 구간의 시작값으로 쓴다. 구간은 실패하면 줄이고 성공하면 늘린다.
  한 번에 많아야 60번 푼다. 처음의 Newton 반복이 성공하면 이 일을 하지 않으므로 다른 회로의 속도는 그대로다.
- **Newton 반복을 끝내는 규칙** (`is_newton_finished`): 전에는 보정량이 1e-12 (상대) 이내일 때만 끝났다. 반올림 때문에 보정량이
  더 줄지 않는 회로는 답을 찾고도 실패했다. 이제 보정량이 더 줄지 않고 1e-10 이내이면 끝낸다.
- **풀이 도중의 특이한 식**: 비선형 회로를 같은 모드에서 한 번이라도 풀었으면, 특이한 식을 만났을 때 바로 멈추지 않는다.
  시간 적분기가 걸음을 줄여 다시 푼다. 처음부터 특이한 회로와
  지원하지 않는 종속 상태는 전처럼 까닭을 적은 오류를 낸다.
- **예제 옮기기** (`benchmarks/simscape_examples/`): 나눈 회로 (Network Coupler), 외부 값에서 시작하는 입력 거름망,
  온도의 차로 적은 매개변수 (`8 degC`는 8 K이다), 이웃 부품을 합친 식 부품에서 부품 안의 신호를 식으로 바꾸기,
  습공기의 변환기와 체적실의 포트 차례, 이름 대신 번호로 적힌 선택값.

케이스 파일의 꼴은 바뀌지 않았다.

## 테스트 결과

- NuriNetwork, NuriSystem, NuriDiagram의 시험과 정리 규칙을 모두 통과했다.
- 새 시험 (`packages/NuriNetwork/test/equation_component.jl` 6-3, 6-4): 입력이 뛰는 조임 회로와 Newton 반복의 끝.
- 예제 128개: 맞음 95, 다름 9, 못 풂 24 (전에는 92, 7, 29). 전에 맞던 92개는 모두 그대로 맞는다.

| 새로 풀린 예제 | 가장 큰 차이 | 걸린 시간 |
|---|---|---|
| `PartitionAModelUsingANetworkCouplerBlock` | 4.6e-8 | 18 s |
| `PneumaticActuationCircuit` | 2.4e-6 | 88 s |
| `BuildingVentilation` | 4.8e-6 | 78 s |
| `EngineCoolingSystem` | 1.3e-4 (다름) | 88 s |
| `WaterHammerEffect` | 5.8e-4 (다름) | 28 s |

## 명세와 다른 점

없음 (명세 파일 없음).

## 읽을 때 주의할 점

- `BuildingVentilation`의 자료에는 벽, 지붕, 바닥의 넓이가 빠져 있다 (예제가 여는 순간에 계산한다). 방의 치수에서 구해 넣었다.
  지붕 넓이 37.5 m²는 정답 값에서 거꾸로 구한 값과도 같다. 바닥 (길이 × 폭)과 벽 (둘레의 절반 × 높이)의 식은 내가 정했고,
  결과가 4.8e-6으로 맞는다.
- `EngineCoolingSystem`은 허용 오차 1e-7로 푼다. 1e-8에서는 유량이 0에 가까운 조임 때문에 걸음이 매우 작아진다.
  1e-6으로 풀어도 차이가 같다. 정답 쪽의 허용 오차 (1e-3)가 차이의 까닭으로 보인다. 더 엄격한 정답으로 확인하지는 않았다.
- `WaterHammerEffect`의 차이 5.8e-4의 원인은 아직 모른다.
- `MedicalVentilatorWithLungModel`은 이제 옮겨지지만 아직 풀지 못한다. 유량이 0에 가까운 조임에서 Newton 반복이 두 값을 오간다.
  다음 일에서 고친다.
- 입력을 나누어 따라가는 일은 60번이 한계다. 매우 큰 변화에서는 여전히 실패할 수 있다.

## 다른 툴보다 덜 정확하거나 느린 것

- `EngineCoolingSystem` (88 s), `PneumaticActuationCircuit` (88 s), `BuildingVentilation` (78 s)은 푸는 데 1분이 넘는다.
- `PneumaticActuatorWithHumidity` (약 130~150 s)와 `GammaStirlingEngine` (280초 안에 끝나지 않음)은 아직 느리다.
- `WaterHammerEffect`는 5.8e-4, `EngineCoolingSystem`은 1.3e-4 다르다.

## 질문

없음.
