# 236 보고서: 입력이 갑자기 바뀌는 회로, 나눈 회로, 미량 기체와 물방울이 있는 습공기, Simscape 예제 8개 더 풀기

명세 파일은 없다. 223, 228, 235에 이은 일이다. 예제마다의 상태는 `docs/simscape-examples.md`에 있다.

## 구현한 것

- **입력이 한순간에 크게 바뀔 때의 풀이** (`follow_inputs!`, `packages/NuriNetwork/src/sparse_algebraic_solve.jl`):
  밸브 면적이 한순간에 바뀌면 앞 순간의 답에서 시작한 Newton 반복이 수렴하지 않을 수 있다. 이때 마지막으로 푼 입력과 상태에서
  새 값까지를 작은 구간으로 나누고, 구간마다 푼 답을 다음 구간의 시작값으로 쓴다. 구간은 실패하면 줄이고 성공하면 늘린다.
  한 번에 많아야 60번 푼다. 처음의 Newton 반복이 성공하면 이 일을 하지 않으므로 다른 회로의 속도는 그대로다.
- **Newton 반복을 끝내는 규칙** (`is_newton_finished`): 전에는 보정량이 1e-12 (상대) 이내일 때만 끝났다. 반올림 때문에 보정량이
  더 줄지 않는 회로는 답을 찾고도 실패했다. 이제 보정량이 더 줄지 않고 1e-10 이내이면 끝낸다.
  보정량이 1e-12 이내이면 걸음을 줄인 반복에서도 끝낸다.
- **두 값을 오가는 Newton 반복** (`cycle_step_scale!`): 유량이 0에 가까운 조임에서는 보정량이 부호만 바꾸며 되풀이될 수 있다.
  10번째 반복 뒤에 보정량이 앞 반복의 반대이면 걸음을 반으로 줄인다. 인공호흡기 예제의 시작 계산이 이것으로 풀린다.
- **풀이 도중의 특이한 식**: 비선형 회로를 같은 모드에서 한 번이라도 풀었으면, 특이한 식을 만났을 때 바로 멈추지 않는다.
  시간 적분기가 걸음을 줄여 다시 푼다. 처음부터 특이한 회로와
  지원하지 않는 종속 상태는 전처럼 까닭을 적은 오류를 낸다.
- **미량 기체와 물방울이 있는 습공기** (`packages/NuriNetwork/src/moist_air_mixture/`): 습공기의 포트가 압력, 온도, 수증기 비율에 더해
  미량 기체 비율과 물방울 비율을 나른다. 저장조, 막음, 저항, 조임, 관, 체적실, 변환기, 원천, 센서와 수분 분리기가 이 방식을 받는다.
  케이스 파일에서 부품 하나라도 미량 기체나 물방울의 키를 쓰면 그 회로망의 습공기 부품을 모두 이 방식으로 만든다.
  이런 키가 없는 회로는 전과 같은 부품을 쓰므로 결과와 속도가 그대로다.
- **유체가 둘인 식 부품** (`equation_component`의 `separate_fluids`): 연료 전지처럼 포트마다 다른 유체를 잇는 부품이다.
  `true`이면 포트마다 자기 쪽 회로의 물성을 쓴다. 습공기 포트 종류는 `moist_air_mixture`다.
- **예제 옮기기** (`benchmarks/simscape_examples/`): 나눈 회로 (Network Coupler), 외부 값에서 시작하는 입력 거름망,
  온도의 차로 적은 매개변수 (`8 degC`는 8 K이다), 이웃 부품을 합친 식 부품에서 부품 안의 신호를 식으로 바꾸기,
  습공기의 변환기와 체적실의 포트 차례, 이름 대신 번호로 적힌 선택값.

케이스 파일에는 새 키만 늘었다. 전에 쓰던 케이스 파일은 그대로 읽는다.

## 테스트 결과

- NuriNetwork, NuriSystem, NuriDiagram의 시험과 정리 규칙을 모두 통과했다.
- 새 시험 (`packages/NuriNetwork/test/equation_component.jl` 6-3, 6-4): 입력이 뛰는 조임 회로와 Newton 반복의 끝.
- 새 시험 (`packages/NuriNetwork/test/moist_air_mixture.jl`): 물성, 야코비안, 닫힌 체적의 보존, 원천, 분리, 습공기 부품과의 일치, 케이스 파일.
- 예제 128개: 맞음 97, 다름 8, 못 풂 23 (전에는 92, 7, 29). 전에 맞던 92개는 모두 그대로 맞는다.

| 새로 풀린 예제 | 가장 큰 차이 | 걸린 시간 |
|---|---|---|
| `PartitionAModelUsingANetworkCouplerBlock` | 4.6e-8 | 18 s |
| `PneumaticActuationCircuit` | 2.4e-6 | 88 s |
| `BuildingVentilation` | 4.8e-6 | 78 s |
| `PipeFlowWithEntrainedWaterDroplets` | 1.1e-6 | 19 s |
| `SimpleDehumidifier` | 2.5e-6 | 12 s |
| `EngineCoolingSystem` | 1.3e-4 (다름) | 88 s |
| `WaterHammerEffect` | 2.6e-4 (다름) | 28 s |
| `MedicalVentilatorWithLungModel` | 6.4e-4 (다름) | 242 s (대부분 첫 번역 시간) |

## 명세와 다른 점

없음 (명세 파일 없음).

## 읽을 때 주의할 점

- `BuildingVentilation`의 자료에는 벽, 지붕, 바닥의 넓이가 빠져 있다 (예제가 여는 순간에 계산한다). 방의 치수에서 구해 넣었다.
  지붕 넓이 37.5 m²는 정답 값에서 거꾸로 구한 값과도 같다. 바닥 (길이 × 폭)과 벽 (둘레의 절반 × 높이)의 식은 내가 정했고,
  결과가 4.8e-6으로 맞는다.
- `EngineCoolingSystem`은 허용 오차 1e-7로 푼다. 1e-8에서는 유량이 0에 가까운 조임 때문에 걸음이 매우 작아진다.
  1e-6으로 풀어도 차이가 같다. 정답 쪽의 허용 오차 (1e-3)가 차이의 까닭으로 보인다. 더 엄격한 정답으로 확인하지는 않았다.
- `WaterHammerEffect`의 차이 2.6e-4의 원인은 아직 모른다.
- `MedicalVentilatorWithLungModel`의 차이는 압축기가 켜지는 짧은 순간의 온도에만 있다 (약 0.002 K). 압력과 유량은 2e-5 안에서 맞는다.
  까닭은 아직 모른다.
- 습공기의 비열과 엔탈피는 Simscape처럼 따로 표에서 읽는다. 그래서 닫힌 체적의 에너지는 드나든 에너지의 약 2e-5만큼 어긋난다.
- 미량 기체와 물방울의 키는 블록 연결 화면의 목록에 아직 나오지 않는다. 케이스 파일에서만 쓸 수 있다.
- `VehicleHVACSystem`과 `AircraftEnvironmentalControlSystem`은 풀리기 시작하지만 28분과 31분에도 끝나지 않아 멈췄다.
  연료 전지는 700기압 수소 탱크의 감압 밸브가 시작 순간에 풀리지 않는다. 수전해는 시간 걸음이 매우 작아 끝나지 않는다. 산소 발생기는 상태 기계 (Stateflow)가 더 필요하다.
- 입력을 나누어 따라가는 일은 60번이 한계다. 매우 큰 변화에서는 여전히 실패할 수 있다.

## 다른 툴보다 덜 정확하거나 느린 것

- `EngineCoolingSystem` (88 s), `PneumaticActuationCircuit` (88 s), `BuildingVentilation` (78 s)은 푸는 데 1분이 넘는다.
- `PneumaticActuatorWithHumidity` (약 130~150 s)와 `GammaStirlingEngine` (280초 안에 끝나지 않음)은 아직 느리다.
- `WaterHammerEffect`는 2.6e-4, `MedicalVentilatorWithLungModel`은 6.4e-4, `EngineCoolingSystem`은 1.3e-4 다르다.

## 질문

없음.
