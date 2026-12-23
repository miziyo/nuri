# 311p 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_electrical/transformers_three_phase.jl`: `TwoWindingTransformerThreePhase` (합성: 권선 변환기,
  릴럭턴스, 맴돌이 고리, 아래 요크 기준 `EECoreReference`).
- `packages/NuriNetwork/src/lib_electrical/case_registry_311p.jl`: 케이스 파일 type 1개.
- `benchmarks/lib_electrical/two_winding_transformer_fixtures.jl`, `bench_two_winding_transformer.jl`: X1~X3와 기준해.
- `packages/NuriNetwork/test/lib_electrical/two_winding_transformer.jl`: 기준값, 부품 연결, 입력 검사, 등록, 기준해.
- PC 311o 기록 `benchmarks/data/simscape_lib_electrical_battery_single_particle_S1.csv`, `_S2.csv` (PR #152의 커밋), 한계 1e-6.

## 테스트 결과

단위 시험 17개 통과. 기준해 오차 X1 3.7e-8, X2 2.7e-15, X3 4.6e-8. 작업 폴더 전체 시험 1818 통과, 정리 규칙 시험 11682 통과. 311o Simscape S1·S2 최대 2.2e-9 (DOPRI5).

## 명세와 다른 점

포화와 시험 자료 매개변수화가 없다. 가정은 docs/tasks/311p.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 합성 부품 안 "ground"가 전기 마디가 됨 | 합성 안 이름은 내부 마디 | 자기 기준 부품 `EECoreReference`, 전기 기준 `ElectricalReference`를 둠 | 해결 |
| 기준해 반올림 1e-8 | 인덕턴스 행렬 조건수 3e8 | 한계 1e-7 | 받아들임 |

## 질문

없음.

## 뒤이은 고침 (311p Simscape 비교)

PC Simscape (R2026a) 기록 X1~X4 (PR #157의 커밋)를 병합했다. 5다리 + R_m에서 귀환 다리 맴돌이 고리가 빠져 있었다
(Yg–Yg 불평형 5다리에서 4.4e-4). `composite_parts`에 "eddy_return"을 더하고 fixture에 X4를 더했다. 기준해는 네 고리
자속 합이 0이라 L이 특이해서 영공간을 뺀 좌표로 푼다. Simscape 차이: X1 3.8e-10, X2 4.5e-15, X3 1.7e-8, X4 2.8e-10.
작업 폴더 전체 시험 1821 통과, 정리 규칙 시험 11800 통과.
