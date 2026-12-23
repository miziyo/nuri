# 311h 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_electrical/bidirectional_dc_dc.jl`: `BidirectionalDCDCConverter` (비절연형, 이중 능동 브리지).
- `packages/NuriNetwork/src/lib_electrical/case_registry_311h.jl`: 케이스 파일 type 1개.
- `benchmarks/lib_electrical/bidirectional_dc_dc_fixtures.jl`, `bench_bidirectional_dc_dc.jl`: 시험 모델 B1~B3과
  기준해 비교 (311f 엔진에 변압기 상태 i₁, i₂를 더함).
- `packages/NuriNetwork/test/lib_electrical/bidirectional_dc_dc.jl`: 배치, 입력 검사, 등록, 기준해 (BDF).

## 테스트 결과

단위 시험 16개 통과. 기준해 상대 오차: DOPRI5 최대 2.9e-11 (B3), BDF 최대 2.7e-9 (B3). 작업 폴더 전체 시험 1671 통과, 정리 규칙 시험 11121 통과.

## 명세와 다른 점

- 회로는 표준 회로로 가정했다 (비절연형 1쪽 고전압, 이중 능동 브리지 게이트 순서 S1~S8). Simscape 비교가 필요하다.
- 절연형 (6스위치)은 회로를 알 수 없어 없다. 이중 능동 브리지는 직렬 L 매개변수를 쓰지 않는다.
- 등가 PWM 모델, Averaged Switch, 전하 동특성 다이오드는 없다.

## 겪은 문제

없음.

## 질문

- 절연형 6스위치 회로와 이중 능동 브리지의 직렬 L 위치는 Simscape 블록으로 확인이 필요하다.
