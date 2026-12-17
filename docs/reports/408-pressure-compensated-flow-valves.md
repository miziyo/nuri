# 408 보고서

## 구현한 것

- `src/lib_fluid_valves/compensated_flow_valves.jl`: `CompensatedFlowValve`와 블록 4개.
- `test/lib_fluid_valves/compensated_flow_valves_408.jl`.
- `src/lib_fluid_valves/temperature_control_valves.jl`: `TemperatureControlledValve`와 블록 3개 (G, TL, MA).
- `src/lib_fluid_valves/cartridge_valve_inserts.jl`: 카트리지 밸브 삽입체 3개 (압력 제어 밸브 틀을 씀).
- `test/lib_fluid_valves/temperature_control_valves_408.jl`, `cartridge_valve_inserts_408.jl`.

## 테스트 결과

- 단위 시험: 압력 보상 29개, 온도 제어 32개, 카트리지 16개 통과. 공급 압력 3 MPa → 6 MPa에서 유량 0.11945 → 0.11962 kg/s (0.14 %).

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 원뿔 자리 야코비안 차분이 어긋남 | 시험점이 표 꺾임점 위 | 시험점을 꺾임점 밖으로 옮김 | 해결 |
| 망 Newton이 t = 0에서 수렴하지 않음 | 내부 미지수 p_M에서 보상 밸브 면적이 급히 바뀜 | p_M을 부품 안에서 풀고 음함수 정리로 기울기 | 해결 |

## 질문

없음.
