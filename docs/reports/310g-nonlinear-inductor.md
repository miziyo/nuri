# 310g 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_electrical/nonlinear_inductor.jl`: `NonlinearInductor`, `nonlinear_inductor_current`.
- `case_registry_310g.jl`: 케이스 파일 type `nonlinear_inductor`.
- `benchmarks/lib_electrical/nonlinear_inductor_fixtures.jl`, `bench_nonlinear_inductor.jl`: N1~N4.
- `packages/NuriNetwork/test/lib_electrical/nonlinear_inductor.jl`.

## 테스트 결과

단위 시험 18개 통과. 기준해 상대 오차: DOPRI5 5.8e-12~1.9e-11, BDF 2.4e-10~4.0e-10.

## 명세와 다른 점

- Φ_off 식과 외삽 규칙은 가정이다. 히스테리시스 선택지가 없다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 선형 경우도 기준해와 4e-8~4e-7 차이 | 자속이 1e-5 Wb 크기인데 절대 허용 오차 1e-12 | 경우별 절대 허용 오차 1e-17 | 해결 |

## 질문

없음
