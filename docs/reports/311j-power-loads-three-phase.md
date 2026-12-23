# 311j 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_electrical/power_loads_three_phase.jl`: `ConstantPowerLoadThreePhase`,
  `DynamicLoadThreePhase` (상태 v_dx, v_qx).
- `packages/NuriNetwork/src/lib_electrical/case_registry_311j.jl`: 케이스 파일 type 2개.
- `benchmarks/lib_electrical/power_loads_three_phase_fixtures.jl`, `bench_power_loads_three_phase.jl`: 시험 모델 P1~P3과
  닫힌 식 기준해.
- `packages/NuriNetwork/test/lib_electrical/power_loads_three_phase.jl`: 포트·상태·시작값, 입력 검사, 등록, 기준해 (BDF).
- 같은 PR: 311g Three-Level Converter Simscape 기록 (PC, `benchmarks/data/simscape_lib_electrical_three_level_converter_T1/T2.csv`)
  병합, 한계 1e-4 → 1e-9 (관측 최대 4.7e-10).

## 테스트 결과

단위 시험 16개 통과. 기준해 상대 오차: DOPRI5 최대 1.5e-11 (P3), BDF 최대 8.4e-10 (P3). 작업 폴더 전체 시험 1704 통과, 정리 규칙 시험 11290 통과.

## 명세와 다른 점

- 전압 측정 거르기와 d·q 전류 식은 311i 문서 식과 같은 꼴로 가정했다. Simscape 비교가 필요하다.
- 개방 고장은 없다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 311g T2 (보호 다이오드 없음)를 Simscape 블록으로 만들 수 없음 | 블록에 "없음" 선택지가 없다 | PC가 Foundation 소자로 회로를 조립해 비교 (4.7e-10). `protection_diode=false`는 Nuri 확장으로 문서에 적음 | 해결 |

## 질문

없음.
