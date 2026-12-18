# 301b 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_electrical/polynomial_sources.jl`: `PolynomialControlledSource`, 항 순서, 값과 기울기, 블록 생성 함수 8개.
- `packages/NuriNetwork/src/lib_electrical/case_registry_301b.jl`: 케이스 파일 type 8개 등록.
- `benchmarks/lib_electrical/polynomial_sources_fixtures.jl`, `bench_polynomial_sources.jl`: 시험 모델 Q1.
- `packages/NuriNetwork/test/lib_electrical/polynomial_sources.jl`.

## 테스트 결과

`julia --project=. test/run_changed.jl`. Q1 기준해 오차 (rtol 1e-10): DOPRI5, BDF 모두 2.2e-16 이하.

## 명세와 다른 점

없음

## 겪은 문제

없음

## 질문

없음
