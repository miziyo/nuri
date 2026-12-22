# 311c 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_electrical/connectors.jl`: 조립 블록 `BusbarThreePhase`, `BusbarDC`, `CableAndConnectors`,
  `awg_diameter_m`, `cable_conductor_values`.
- `case_registry_311c.jl`: 케이스 파일 type 3개.
- `benchmarks/lib_electrical/connectors_fixtures.jl`, `bench_connectors.jl`: B1, D1, C1.
- `packages/NuriNetwork/test/lib_electrical/connectors.jl`.

## 테스트 결과

단위 시험 20개 통과. 기준해 상대 오차: DOPRI5 최대 9.7e-11, BDF 최대 7.2e-10. 작업 폴더 전체 시험 1576 통과, 정리 규칙 시험 10669 통과.

## 명세와 다른 점

- Busbar 두 종의 측정 포트 (Vt, ph, P, Q)는 없다. 문서는 시간 영역 값이 근사라고만 쓰고 식을 주지 않는다. 정격 전압과
  주파수는 저장만 한다.
- Cable and Connectors: 재료 표 (Copper, Aluminum 등)의 전도도가 문서에 없어 전도도를 직접 준다 (기본 5.96e7 S/m는 문서
  Custom 기본값). 핀 사이 누설은 연결자 안쪽 핀 마디 사이에 둔다 (가정). 열·고장 선택지는 없다. 여러 도체 포트는
  배열 대신 펼친 포트다.

## 겪은 문제

없음

## 질문

없음
