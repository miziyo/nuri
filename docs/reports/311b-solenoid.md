# 311b 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_electrical/solenoid.jl`: `solenoid_inductance_constants`, `Solenoid` (상태 Ψ, x, 질량이
  있으면 u), `solenoid_plunger_force_N`.
- `case_registry_311b.jl`: 케이스 파일 type `solenoid`.
- `benchmarks/lib_electrical/solenoid_fixtures.jl`, `bench_solenoid.jl`: P1, Z1.
- `packages/NuriNetwork/test/lib_electrical/solenoid.jl`.

## 테스트 결과

단위 시험 15개 통과. 기준해 상대 오차: DOPRI5 최대 5.4e-11, BDF 최대 1.1e-8 (P1, 멈춤 접촉 꺾임). 작업 폴더 전체 1556개, 정리 규칙 10629개 통과.

## 명세와 다른 점

- 멈춤 힘 식이 문서에 없다. 침투량에 비례하는 강성 힘과 침투 중 감쇠 (−k_c δ − λ_c u)로 두었다. Simscape 멈춤
  모델과 되튐 모양이 다를 수 있다.
- 인덕턴스는 L = 1/(α + β x)이고 상수 항이 없다 (문서 dL/dx 식에서 적분).
- 처음 행정 매개변수 (문서는 Stroke X를 처음 공기 틈이라고 쓴다)는 `initial_stroke_m` (기본 5 mm)로 따로 둔다.
- 열 포트 선택지는 없다.

## 겪은 문제

없음

## 질문

없음
