# 309b 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_electrical/coupled_lines.jl`: `CoupledLines`, `CoupledLinesPair`, `CoupledLinesThreePhase`,
  `ee_symmetric_inverse` (Cholesky로 양의 정부호 검사).
- `case_registry_309b.jl`: 케이스 파일 type `coupled_lines_pair`, `coupled_lines_three_phase`.
- `benchmarks/lib_electrical/coupled_lines_fixtures.jl`, `bench_coupled_lines.jl`: C1, C2.
- `packages/NuriNetwork/test/lib_electrical/coupled_lines.jl`.

## 테스트 결과

단위 시험 14개 통과. 기준해 상대 오차 (DOPRI5 / BDF): C1 3.1e-11 / 1.4e-9, C2 4.3e-11 / 1.5e-9.

## 명세와 다른 점

- 3상 고장 (Faults) 선택지가 없다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 없음 | | | |

## 질문

없음
