# 501k 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_fluid_systems/tl_pipe_sections.jl`: `FluidsPipeSectionTL` (열전달 4방식, 단면 모양 층류 값, 유연한 벽, 관성과 유연한 벽), `FluidsPipeIncompressibleTL` (압축성 없음, 상태 T_I와 p*).
- `tl_pipe.jl`: `FluidsPipeTL`의 새 키워드와 갈래 (기본은 `PipeTL`, 마찰·높이만 `FluidsPipeSegmentTL`), 분할마다 시작값 벡터, 기본 거칠기 commercial 1.52e-6 m.
- `case_registry_fluid_systems.jl`: `fluids_pipe_tl` 새 키 (`heat_transfer`, `wall`, `roughness_spec` 기호 포함).
- 시험 `packages/NuriNetwork/test/lib_fluid_systems/tl_pipe_sections.jl`.
- MATLAB 스크립트와 Simscape 기록은 PC가 만들었다 (`docs/reports/501k-tl-pipe-probe.md`).

## 테스트 결과

- Simscape 동적 기록 (BDF rtol 1e-9): K1 6.7e-9, K2 1.3e-8, K3 7.9e-10, K4 1.35e-8 (ṁ, Φ_A, Q_H, 첫 분할 끝 p·T 중 기록 최댓값으로 나눈 최대 차이).
- 열전달 탐침 12개 (식에 기록 값): 최대 2.0e-13.
- 단면 모양 탐침 54개: 층류 손실 1e-14, 열 유량 1.3e-10 (가장 얇은 환형, 나머지 2e-14).

## 명세와 다른 점

없음 (Simscape가 무시하는 매개변수를 Nuri는 쓴다는 점은 명세 "Simscape와 다른 점").

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| K3 첫 값이 4e-7 다르다 | Simscape p* 시작은 시작 시각 p_I, Nuri는 `initial_pressure_Pa` | 시험에서 2.65e5 Pa (시작 p_I)를 준다 | 받아들임 |
| K4 Q_H 부호 | 열 유량 센서 방향 | 센서 출력이 기록 Q_H와 같은 부호임을 확인 | 해결 |
| 기본 거칠기 15e-6 → 1.52e-6 | Simscape 기본값 (CommercialPipe) | 기존 시험은 거칠기를 직접 준다 | 해결 |

## 질문

`FluidsPipeIL`의 직사각형 층류 표와 면적 표 아래 끝 외삽은 TL과 다를 수 있다 (IL 블록은 확인하지 않음).
