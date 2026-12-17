# 202b 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_driveline/cable_rope.jl`: 장력 식 `cable_tension`, `Cable`, `RopeDrum`.
- `packages/NuriNetwork/src/lib_driveline/air_spring.jl`: `AirSpring` (폴리트로프 압축).
- `packages/NuriNetwork/src/lib_driveline/shock_absorber.jl`: 합성 부품 `ShockAbsorber`.
- `packages/NuriNetwork/test/lib_driveline/ropes_springs.jl`: 포트, 모드, 장력 자르기, 등온 공기 스프링 힘.
- `benchmarks/lib_driveline/ropes_springs_fixtures.jl`, `bench_ropes_springs.jl`: 모델 R1~R4.

## 테스트 결과

`julia --project=. test/run_changed.jl`: 통과.

| 모델 | DOPRI5 | BDF |
|---|---|---|
| R1 케이블 | 3.7e-9 | 3.9e-9 |
| R2 로프 드럼 | 1.2e-9 | 1.4e-9 |
| R3 공기 스프링 | 5.0e-10 | 1.0e-8 |
| R4 충격 흡수기 | 1.5e-10 | 9.3e-9 |

Simscape 비교: CSV가 없어 건너뛰었다.

## 명세와 다른 점

없음

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 첫 R2 모델에서 로프 B가 한 번도 팽팽해지지 않았다 | 처음 늘어남 0에서 드럼이 B를 풀기만 했다 | 두 로프에 처음 늘어남 (0.01, 0.02 m)을 줬다 | 해결 |
| 케이블 감쇠가 있을 때 팽팽해지는 순간 장력이 c ẋ만큼 뛴다 | 모드 전환 식 | 기준해는 c = 0으로 세웠다. Simscape 비교에서 확인한다 | 받아들임 |

## 질문

없음
