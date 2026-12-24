# 312o 보고: Gate Multiplexer 5종, 마디 배열 연결자 3종

Electrical 246 → 252/285 (Two-, Four-, Six-, Eight-, Twelve-Pulse Gate Multiplexer, Array of Electrical Nodes).
Battery 14 → 16/16 (Array of Electrical Nodes Connector, Array of Thermal Nodes Connector). 블록 원본은 열지 않았다.
식 출처는 MathWorks 문서 (포트 이름, 연결 변환기)와 PC Simscape 측정 (docs/problems/312o-pc-probe.md)이다.

## 구현한 것
- `gate_multiplexer.jl`
  - `GateMultiplexer(; pulses, gate_control=:ps, reference_ports=:grounded)`. Nuri에는 벡터 포트가 없고 변환기 게이트가
    회로망 입력이므로, 출력 k = 소자 k의 게이트 값인 회로망 부품이다. 출력을 같은 NetworkBlock의 변환기 입력에 잇는다.
    - PS: 포트 없음, 입력 k = 출력 k (PC 측정: PS 포트 순서 = 벡터 순서, Six-Pulse도 aH, aL, bH, bL, cH, cL).
    - Electrical: 포트는 Simscape 아이콘 순서 (예: Four-Pulse G1, a, G3, b, G2, G4, L), 출력 = 게이트 − 짝 기준.
      게이트 포트 전류 0. 기준 포트는 Simscape처럼 접지로 단락 (`:grounded`, 기본) 또는 전류 0 (`:floating`, 물리 방식).
  - `NodeArrayConnector(; elements, domain=:electrical)`: 입력 배열들의 원소 포트와 출력 원소 포트를 순서대로 단락
    (`:thermal`이면 열 영역).
- `case_registry_312o.jl`: CLI `gate_multiplexer`, `node_array_connector`.
- 벤치마크 `bench_gate_multiplexer.jl`, 단위 시험 `test/lib_electrical/gate_multiplexer.jl` (33).

## 테스트 결과
| 비교 | 값 | 한계 |
|---|---|---|
| Simscape six_pulse_ps (Converter (Three-Phase), 바뀌는 순간 ±20 µs 뺌) | 7.3e-13 | 1e-5 |
| Simscape six_pulse_electrical (분리된 게이트 원천, 기준 포트 접지) | 7.3e-13 | 1e-5 |
| 311f 인버터 V1 + PS 멀티플렉서, 기준해 | 2e-11 이하 | 1e-9 |
| 311f 인버터 V1 + Electrical (`:floating`), 부하 전류 (상태) | 2e-11 이하 | 1e-9 |
| 출력 순서 10가지, 분리된 게이트 원천 5가지 | 2e-15 | 1e-9, 1e-12 |
| 마디 배열 연결자 (전기 원소 3개, 열 질량 둘) | 1e-12, 해석해 1e-8 | |

## 남은 일
- 회로망 출력을 같은 회로망 입력에 되먹일 때 상태가 있는 회로에서는 기록 점의 대수 출력이 틀린 스위치 모드 값으로 나온다
  (docs/problems/312o-network-self-loop.md). 공통 풀이기 문제라 1D 풀이기 스레드가 고친다. 고침이 병합되면 V1 Electrical
  시험에 직류 원천 전류 비교를 다시 넣는다. Simscape 사례 (저항 부하, 상태 없음)는 이 문제가 나타나지 않았다.
- Bidirectional DC-DC Converter의 절연형 (6펄스) 구성은 Nuri에 없다 (PC 측정 3절).
