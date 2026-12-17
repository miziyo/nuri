# 407 보고서

## 구현한 것

- `src/lib_fluid_valves/valve_actuators.jl`: `SpoolOrificeFlowForceIL`, `ProportionalValveActuator`, `PressureForceActuator`와 블록 6개.
- `test/lib_fluid_valves/valve_actuators_407.jl`.

## 테스트 결과

- 단위 시험 27개 통과. 망 해석해 비교 오차 1e-9 이하 (비례 작동기, 파일럿 작동기).
- 상태 방정식이 1차 지연 하나라 해석해를 기준으로 썼다. 별도 벤치마크 파일은 없다.

## 명세와 다른 점

- 17개 가운데 8개만 했다. 나머지 9개는 .ssc를 본 뒤 한다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| Hydraulics 작동기 문서가 열리지 않음 | mathworks 문서 주소가 바뀜 (client_error) | IL 식을 가정 | 결정 대기 (.ssc) |
| 포트 없는 부품이 망에서 되는지 | 앞선 예가 없었다 | 비례 작동기 망 시험으로 확인 | 해결 |

## 질문

없음.
