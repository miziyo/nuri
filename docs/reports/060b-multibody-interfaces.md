# 060b 보고서

Codex 사용량 한도 동안 검수 에이전트가 직접 구현했다 (사용자 결정 2026-12-14).

## 구현한 것

- `packages/NuriNetwork/src/multibody_interfaces.jl`: `RotationalMultibodyInterface`, `TranslationalMultibodyInterface` (선택 속도 거름 포함).
- `packages/NuriNetwork/src/NuriNetwork.jl`, `network_case.jl`: include와 export, 사례 파일 타입 `rotational_multibody_interface`, `translational_multibody_interface`.
- `packages/NuriNetwork/src/dependent_states.jl`: 인터페이스가 있는 회로망의 오류에 `velocity_filter_s` 안내를 더함. 다른 회로망의 오류 문구는 그대로다.
- `packages/NuriNetwork/test/multibody_interfaces.jl`: 단위 시험 38개.
- `examples/multibody/cart_pendulum_interface.toml` (MI1).
- `benchmarks/bench_multibody_interface.jl`, `multibody_interface_fixtures.jl`, `benchmarks/matlab/multibody_interface_reference.m`, `simscape_multibody_interface.m`, `benchmarks/data/`의 기록 4개.
- `Manifest.toml`: 3D 패키지를 더한 뒤의 `Pkg.resolve()`.

## 테스트 결과

- `julia --project=. -e "using Pkg; Pkg.test()"`: 모두 통과 (패키지 시험 120710개, 정리 규칙 5474개, 명령행 시험).
- `julia --project=. benchmarks/run.jl`: 4420개 모두 통과. 059h 기록의 줄은 모두 그대로이고 MULTIBODY_INTERFACE 줄 19개만 늘었다.
- 위 실행은 1D 병렬 작업 틀 (PR 10)을 합치기 전의 커밋이다. PR 10은 NuriNetwork에 빈 include 파일만 더한다. 합친 뒤 인터페이스, 기계 부품, 기구 시험과 예제 명령행 실행, 정리 규칙을 다시 확인했다.
- 기준해와의 최대 상대 차이 (rtol 1e-6, 1e-8, 1e-10):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| MI1 (스프링·감쇠기) | 1.5e-6, 1.5e-8, 1.5e-10 | 9.6e-6, 2.2e-7, 5.0e-9 | 9.4e-6, 2.2e-7, 5.0e-9 |
| MI2 (질량·관성 직접, 거름 1e-3 s) | 3.0e-4, 2.5e-6, 1.6e-8 | 7.3e-6, 2.1e-7, 3.4e-9 | 5.1e-5, 2.2e-7, 2.0e-9 |

- Simscape 기록과의 차이 (rtol 1e-10): 1.6e-8 안.

## 명세와 다른 점

없음

## 겪은 문제

`docs/problems/060b-multibody-interfaces.md`에 적었다. 중요한 것 하나: 관성을 인터페이스에 바로 이으면 Simscape는 속도 신호를 1 ms로 거른다. 이 해는 정확한 강체 연결과 다르다 (시험 진자에서 2 s에 1.5e-2 rad).

## 질문

없음
