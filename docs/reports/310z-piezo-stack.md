# 310z 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_electrical/piezo_stack.jl`: `piezo_stack_coefficients`, `PiezoStackCore` (상태 v, x,
  내부 미지수 전류), 조립 블록 `PiezoStack` (Mass, TranslationalDamper를 붙임).
- `case_registry_310z.jl`: 케이스 파일 type `piezo_stack`.
- `benchmarks/lib_electrical/piezo_stack_fixtures.jl`, `bench_piezo_stack.jl`: D1, M1.
- `packages/NuriNetwork/test/lib_electrical/piezo_stack.jl`.

## 테스트 결과

단위 시험 18개 통과. 기준해 상대 오차: DOPRI5 최대 3.0e-10, BDF 최대 6.0e-9. 작업 폴더 전체 1527개, 정리 규칙 10504개 통과.

## 명세와 다른 점

- 문서는 구성식만 쓰고 적층 집중 계수 식을 쓰지 않는다. 층 N개가 전기 병렬, 기계 직렬이라고 보고 유도했다 (task 문서).
- 데이터시트 "Capacitance"는 자유 (응력 일정) 용량 C_T로 보았다. 고정 용량은 C_T − α²/k다.
- 데이터시트 "Stack length"는 식에 쓰지 않는다 (변위 x는 0에서 시작하는 상대 변위).
- 압전 핵심의 단자 전압은 상태 v와 같다 (직렬 저항 없음). 이상 전압원에 바로 이으면 처음 전압을 원천과 같게 준다.

## 겪은 문제

없음

## 질문

없음
