# 311f 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_electrical/three_phase_converters.jl`: `ConverterThreePhase` (6펄스 브리지),
  `RectifierThreePhase` (다이오드 브리지).
- `packages/NuriNetwork/src/lib_electrical/dc_dc_converters.jl`: `DCDCConverter`의 포트 수를 3상 브리지에서 5개로 둔다.
- `packages/NuriNetwork/src/lib_electrical/case_registry_311f.jl`: 케이스 파일 type 2개.
- `benchmarks/lib_electrical/three_phase_converters_fixtures.jl`, `bench_three_phase_converters.jl`: 시험 모델 R1, V2, V1과
  기준해 비교.
- `packages/NuriNetwork/test/lib_electrical/three_phase_converters.jl`: 배치, 등록, 기준해 (BDF).

## 테스트 결과

단위 시험 17개 통과. 기준해 상대 오차: R1 BDF 1.6e-6, V2 BDF 1.6e-6, V1 DOPRI5 9.3e-12, BDF 5.9e-10.
작업 폴더 전체 시험 1639 통과, 정리 규칙 시험 10893 통과.

## 명세와 다른 점

- 포트는 펼친 꼴 (a, b, c)만 있다. 합성 3상 포트, 등가 PWM 모델, Averaged Switch, 열 포트, 전하 동특성 다이오드는 없다.
- 게이트 벡터 순서는 문서에 없어 Six-Pulse Gate Multiplexer 입력 목록 순서로 가정했다. 311g에서 Simscape 비교로
  aH, aL, bH, bL, cH, cL임을 확인해 고쳤고, 꺼짐 컨덕턴스 기본값도 1e-6 S로 고쳤다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| R1 기준해가 NaN | 다이오드가 모두 꺼지면 정류기 마디가 원천 L (전류 상태)로만 이어져 접지 경로가 없다 | 시험 원천 L 누설 1e-6 S | 우회 |
| 정류기 기준해가 같은 다이오드를 끝없이 뒤집음 | 전류가 0을 지난 직후 반대 모드 감시 값도 반올림 크기 (1e-14 V)로 양수 | 감시 값 여유 1e-9 V | 해결 |
| R1·V2 기준해 오차 1.6e-6 (두 풀이기가 같은 값) | 회로망 풀이기 다이오드 사건 위치 허용차 (약 3e-10 s × di/dt 5e5 A/s) | 한계 3.2e-6으로 받아들임 | 받아들임 |
| 정류기 DOPRI5가 180초 | 꺼진 다이오드 누설과 원천 L이 고유값 −5e7 1/s를 만들어 강성 | 정류기 벤치는 BDF만 | 우회 |

## 질문

- 게이트 벡터 순서 (Six-Pulse Gate Multiplexer)는 MATLAB으로 확인이 필요하다.
