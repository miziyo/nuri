# 408 보고서

## 구현한 것

- `src/lib_fluid_valves/compensated_flow_valves.jl`: `CompensatedFlowValve`와 블록 4개.
- `test/lib_fluid_valves/compensated_flow_valves_408.jl`.

## 테스트 결과

- 단위 시험 29개 통과. 공급 압력 3 MPa → 6 MPa에서 유량 0.11945 → 0.11962 kg/s (0.14 %).

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 망 Newton이 t = 0에서 수렴하지 않음 | 내부 미지수 p_M에서 보상 밸브 면적이 급히 바뀜 | p_M을 부품 안에서 풀고 음함수 정리로 기울기 | 해결 |

## 질문

없음.
