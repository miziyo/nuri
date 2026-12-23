# 311g 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_electrical/three_level_converter.jl`: `ThreeLevelConverterThreePhase` (NPC).
- `packages/NuriNetwork/src/lib_electrical/dc_dc_converters.jl`: `DCDCConverter` 포트 수에 3준위 (6개)를 더했다.
  비동기형 Buck·Boost·반전 Buck-Boost 스위치에 보호 다이오드를 넣었다 (`protection_diode`, Simscape 비교 결과).
- `packages/NuriNetwork/src/lib_electrical/three_phase_converters.jl`: Converter (Three-Phase) 게이트 순서를
  aH, aL, bH, bL, cH, cL로, 꺼짐 컨덕턴스 기본값을 1e-6 S로 고쳤다 (Simscape 비교 결과).
- `packages/NuriNetwork/src/lib_electrical/case_registry_311g.jl`: 케이스 파일 type 1개.
- `benchmarks/lib_electrical/three_level_converter_fixtures.jl`, `bench_three_level_converter.jl`: 시험 모델 T1, T2.
- `benchmarks/matlab/lib_electrical_converters_simscape.m`, `benchmarks/data/simscape_lib_electrical_*.csv` (13개): PC
  Simscape (R2026a) 기록. 311d·311e·311f 벤치의 Simscape 한계를 1e-4에서 2e-8, 8e-9, 4e-6으로 좁혔다.

## 테스트 결과

단위 시험 14개 통과. 기준해 상대 오차: DOPRI5 최대 1.6e-11, BDF 최대 4.2e-10.
Simscape 대비 (311d·311e·311f): K1~K5 최대 7.8e-9, C1~C5 최대 3.3e-9, R1·V2 1.9e-6, V1 5.9e-10.
작업 폴더 전체 시험 1655 통과, 정리 규칙 시험 11051 통과.

## 명세와 다른 점

- 팔 안 게이트 순서 (S1~S4)와 클램프 다이오드 연결은 표준 NPC 회로로 가정했다 (Simscape 비교 대기).
- 합성 3상 포트, Averaged Switch, 열 포트, 전하 동특성 다이오드는 없다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| T1 오차 9e-7 (BDF), DOPRI5 1.2 | 게이트 문턱 ±0.5의 전환 시각이 기록 시각 (0.5 ms 배수)과 겹쳐 기록 값이 전환 앞뒤로 갈림 | 문턱 ±0.45 | 해결 |
| 비동기형 변환기 K2·K3가 Simscape와 4e-5 차이 | Simscape는 비동기형 스위치에도 역병렬 보호 다이오드가 있다 | 보호 다이오드 추가 → 7.4e-9 | 해결 |
| Converter (Three-Phase) 게이트 순서가 Simscape와 다름 | 가정 (위 a, b, c, 아래 a, b, c)이 틀림 | aH, aL, bH, bL, cH, cL로 고침 | 해결 |

## 질문

없음.
