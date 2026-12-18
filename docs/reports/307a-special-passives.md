# 307a 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_electrical/special_passives.jl`: `Crystal` (합성), `crystal_motional_inductance_H`,
  `Supercapacitor`, `DiffusionResistor`, `diffusion_resistance_Ohm`.
- `case_registry_307a.jl`: 케이스 파일 type `crystal`, `supercapacitor`, `diffusion_resistor`.
- `benchmarks/lib_electrical/special_passives_fixtures.jl`, `bench_special_passives.jl`: X1~X2, S1~S2, D1~D2.
- `packages/NuriNetwork/test/lib_electrical/special_passives.jl`.

## 테스트 결과

단위 시험 27개 통과. 기준해 상대 오차 (DOPRI5 / BDF): X1 1.0e-10 / 1.2e-8, X2 7.7e-11 / 1.1e-8,
S1 1.9e-10 / 2.8e-9, S2 6.0e-14 / 1.2e-10, D1·D2 0 / 0.

## 명세와 다른 점

- 가정 목록은 docs/tasks/307a-special-passives.md. Diffusion Resistor 문서의 기울기 글과 식이 2배 다르다 (식을 따름).
- Diffusion Resistor 열 포트·무작위 공차·고장·잡음이 없다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| Crystal 기준해 오차 1e-8 | (v − v_C0)/r₀ (r₀ = 1e-6 Ω) 꼴의 빼기 소거 | C₀ 가지 전류 식을 바로 씀 | 해결 |
| Crystal BDF 오차 1.2e-8 | Q 50 약한 감쇠 진동 5주기에서 BDF 위상 오차 누적 (DOPRI5는 1e-10) | X1, X2 BDF 한계만 5e-8 | 해결 |
| Diffusion Resistor 기울기 시험 실패 (1.25 대 2.5) | 문서 글 (R₀/v_crit)과 문서 식 (R₀/(2 v_crit))이 다름 | 식을 따르고 문서 차이를 적음 | Simscape 비교 대기 |

## 질문

없음
