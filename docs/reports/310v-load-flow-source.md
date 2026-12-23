# 310v 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_electrical/load_flow_source.jl`: 생성자 `LoadFlowSource` (Swing, 직렬 임피던스 원천).
- `case_registry_310v.jl`: 케이스 파일 type `load_flow_source`.
- `benchmarks/lib_electrical/load_flow_source_fixtures.jl`, `bench_load_flow_source.jl`: W1, Z1.
- `packages/NuriNetwork/test/lib_electrical/load_flow_source.jl`.

## 테스트 결과

단위 시험 12개 통과. 작업 폴더 전체 1437개, 정리 규칙 10179개 통과. 기준해 상대 오차: DOPRI5 1.8e-11, BDF 4.6e-10.

## 명세와 다른 점

- PV, PQ 모선은 없다. Simscape는 초기화 풀이기가 내부 원천의 크기·위상을 찾아 정상 상태에서 시작하는데, Nuri에는
  회로망 load-flow 초기화가 없다.
- Swing 모선은 위상 0, 임피던스 없음만 된다 (임피던스가 있으면 단자 전압을 지키는 내부 원천을 초기화로 찾아야 한다).
- 최소 전압, 위상 탐색 범위 매개변수는 초기화용이라 없다. Expanded 포트 선택지는 없다 (a, b, c, n 포트).

## 겪은 문제

없음

## 질문

없음
