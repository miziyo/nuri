# 311m 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_electrical/average_value_chopper.jl`: `AverageValueChopper` (class A~E, 모드 = i₂ 경계).
- `packages/NuriNetwork/src/lib_electrical/case_registry_311m.jl`: 케이스 파일 type 1개.
- `benchmarks/lib_electrical/average_value_chopper_fixtures.jl`, `bench_average_value_chopper.jl`: H1~H5와 닫힌 식 기준해.
- `packages/NuriNetwork/test/lib_electrical/average_value_chopper.jl`: 비, 효율 표, 입력 검사, 등록, 기준해 (BDF).
- 311h `bidirectional_dc_dc.jl` (2차 극성, 직렬 L·R_l), fixture B4 추가, Simscape 한계 5e-8.
- 311i `ac_dc_converter.jl` (기생 컨덕턴스 교류 포트), fixture 기준해, Simscape 한계 5e-10.
- 311j Simscape 한계 1.7e-9. PC 기록 (PR #138의 커밋): `benchmarks/data/simscape_lib_electrical_{bidirectional_dc_dc_B1..B4,
  ac_dc_converter_A1·A2, power_loads_three_phase_P1..P3}.csv`, `benchmarks/matlab/lib_electrical_converters_simscape.m`.

## 테스트 결과

단위 시험 19개 통과 (311h 20, 311i 17도 다시 통과). Chopper 기준해 오차 2e-16. Simscape: B1~B4 최대 2.6e-8, A1·A2
2.5e-10, P1~P3 8.4e-10. 작업 폴더 전체 시험 1762 통과, 정리 규칙 시험 11483 통과.

## 명세와 다른 점

없음 (식은 PC 측정으로 정함).

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 311h B3 Simscape 오차 3.4 | 변압기 2차 극성 반대, 직렬 L 위치 가정이 틀림 | PC 측정대로 고침 | 해결 |
| 311i A1·A2 Simscape 8e-6 | 기생 컨덕턴스 위치 가정이 틀림 | 교류 포트로 옮김 | 해결 |
| Chopper 문서 표가 깨짐 | 문서 문제 | PC 블랙박스 측정 | 해결 |

## 질문

없음.
