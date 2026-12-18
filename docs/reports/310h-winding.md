# 310h 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_electrical/magnetic_winding.jl`: `Winding` (합성 부품).
- `case_registry_310h.jl`: 케이스 파일 type `winding`.
- `benchmarks/lib_electrical/winding_fixtures.jl`, `bench_winding.jl`: W1~W2.
- `packages/NuriNetwork/test/lib_electrical/winding.jl`.

## 테스트 결과

단위 시험 11개 통과. 기준해 상대 오차: DOPRI5 1.9e-11~1.2e-10, BDF 3.0e-10~1.0e-9.

## 명세와 다른 점

- 고장과 열 포트가 없다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| W2 기준해와 처음 자속 부호가 반대 | 변환기 상태 자속은 권선 안 N → S 방향이라 바깥 핵 자속은 −φ₀ | 기준해의 처음 전류를 −ℛ_c φ₀/N로 고치고 docstring에 적음 | 해결 |

## 질문

없음
