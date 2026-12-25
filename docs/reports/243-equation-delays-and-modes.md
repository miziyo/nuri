# 243 보고서: 식 부품의 시간 지연과 모드 전환, 기체 물성표, 전동기 정격값

명세 파일은 없다. 223, 228, 235~238에 이은 일이다. 예제마다의 상태는 `docs/simscape-examples.md`에 있다.

## 구현한 것

- **식의 시간 지연** (`packages/NuriNetwork/src/equation_delays.jl`): 식 부품 (`equation`)의 식에 `delay(식, 지연 시간, 최대 지연)`을 쓴다.
  넷째 값은 시작 전의 값이다. 지연 시간은 시간에 따라 바뀌어도 된다. 받아들인 걸음의 값을 기록하고 4차 다항식으로 잇는다.
- **식의 모드 전환** (`packages/NuriNetwork/src/equation_modes.jl`): 케이스 키 `modes`와 `transitions`를 더했다. 모드마다 다른 식은 이름
  `mode` (번호, 1부터)로 고른다. 전환은 `"free -> contact: x < 0"`으로 쓴다. `"free -> free: x < 0 && v < 0; velocity = -0.8 * v"`처럼
  전환 순간에 속도를 바꿀 수 있다. 이때 이어진 질량의 속도를 충격량으로 함께 맞춘다.
- **충격과 정지 마찰** (`packages/NuriNetwork/src/impulse_reset.jl`): 마찰로 붙어 있던 질량은 충격을 받으면 미끄러진다. 전에는 붙은 채로
  두 질량이 충격량을 나누었다. 정지 마찰이 버티는 충격량보다 크면 놓는다.
- **0에서 시작하는 정상 상태** (`packages/NuriSystem/src/steady_start.jl`): 모든 미분이 정확히 0이면 가짜 시간 간격을 5배씩 키운다.
  전에는 간격이 커지지 않아 200번 반복 뒤에 실패했다.
- **기체 물성표** (`packages/NuriNetwork/src/gas_table_models.jl`): Gas Properties (G)의 새 키 `gas_spec`에 완전 기체 (`perfect`) 밖에
  반완전 기체 (`semiperfect`, 온도의 표)와 실제 기체 (`real`, 온도와 압력의 표)를 준다. Simscape와 같은 식으로 보간한다. 저장조, 관, 조임, 유동
  저항, 체적실, 원천, 센서, 기계 변환기가 쓴다. Fluids 라이브러리의 기체 블록은 아직 완전 기체만 받고, 표를 주면 오류를 낸다.
- **전동기 정격값** (`packages/NuriNetwork/src/lib_electrical/brushed_motors.jl`): DC Motor의 정격 부하 방식에서 감쇠 대신 무부하 전류를
  받는다. 저항, 역기전력 상수, 감쇠를 세 식에서 바로 구한다.
- **예제 옮기기** (`benchmarks/simscape_examples/`): 자체 부품의 모드 표와 지연을 옮긴다. Probe 블록, Battery (무한 용량), DC Motor, Gate Driver,
  이상 MOSFET (전기 게이트, 온도와 전류의 켜짐 전압 표)을 옮긴다.
  PID 제어기의 Ideal 형식은 비례 이득을 합 뒤에 곱한다. 전에는 앞에서 곱해 되감기 신호와 적분기의 처음 값이 틀렸다.

케이스 파일에는 새 키 `modes`, `transitions`, 기체 물성의 `gas_spec`과 표 (`T_TLU` 등), 식 안의 `delay`, `mode`만 늘었다. 전에 쓰던 케이스 파일은 그대로 읽는다.

## 테스트 결과

- NuriNetwork (라이브러리 폴더 4개 포함), NuriSystem, NuriDiagram, NuriMultibody의 시험과 정리 규칙을 모두 통과했다.
- 전에 맞던 예제를 모두 다시 풀었다. 나빠진 예제는 없다.
- `packages/NuriDiagram/test/catalog_tests.jl`의 목록에 `gas_properties_g`의 `gas_spec`을 더했다. 준완전 기체와 실제 기체는 표를 함께 적어야 한다. 표가 없으면 오류를 낸다.

| 새로 맞은 예제 | 가장 큰 차이 | 걸린 시간 |
|---|---|---|
| `VariableTransportDelay` | 2.0e-5 | 17 s |
| `MassOnCartUsingAnIdealHardStop` | 3.1e-7 | 28 s |
| `NonlinearInductor` | 2.0e-6 | 16 s |
| `CircuitBreakerWithProbeBlock` | 1.5e-7 | 41 s |
| `SimpleMotorArmatureWindingFault` | 1.3e-7 | 34 s |
| `BraytonCycleGasTurbineWithCustomComponents` | 1.9e-7 | 163 s |
| `ParameterizedMOSFET` | 3.2e-13 | 35 s |
| `InterpretingAngleDiscsOnCompliantShaft` | 2.7e-6 | 21 s |
| `OpAmpCircuitDifferentiator` | 7.2e-5 | 37 s |

추가 제품 없이 열리는 128개 가운데 117개가 맞고, 10개는 풀리지만 다르고, 1개는 아직 풀지 못한다.

## 명세와 다른 점

없음 (명세 파일 없음).

## 읽을 때 주의할 점

- `SimpleMotorArmatureWindingFault`는 고장 전의 정상 전동기다. 자료의 모델에 고장이 켜져 있지 않다. 고장 자체는 견주지 않았다.
- 지연 시간은 0보다 커야 정확하다. 걸음 안의 값이 필요하면 지금 값과 이어서 구한다.
- `ParameterizedMOSFET`은 마디의 전압과 온도만 견주었다. MOSFET의 스위칭 에너지는 옮기지 않았다. 그래서 열 포트가 온도원에 바로 이어진
  회로만 받는다. 이 MOSFET은 Nuri의 새 블록이 아니라 예제 도구가 만드는 식 부품이다.
- `InterpretingAngleDiscsOnCompliantShaft`와 `ConfiguringHardStopsPreloadedSpring`은 시작 속도와 길이에 정답의 첫 값을 쓴다. Nuri는 시작 순간의
  힘이나 토크 목표를 풀지 않는다.
- `ConfiguringHardStopsPreloadedSpring`의 차이는 1.0에서 2.8e-3으로 줄었다. 남은 차이는 정답 쪽의 오차다. 감쇠 없는 진동의 위상을 정확한
  진동수 √(k/m)과 견주면 7초 동안 정답은 2.9e-3 rad, Nuri는 1.3e-3 rad (허용 오차 1e-10이면 5e-6 rad) 밀린다.
- `OpAmpCircuitDifferentiator`는 허용 오차 1e-13으로 풀어야 맞는다. 기본값 1e-8에서는 Nuri의 출력이 7배 틀린다. Simscape는 1e-9로 풀어도 맞는다.
  이런 회로에서 Nuri의 기본 허용 오차는 믿을 수 없다. 고치지 않았다.
- 남은 예제: `OxygenConcentrator`는 상태 기계 (Stateflow)가 필요하다.

## 질문

없음.
