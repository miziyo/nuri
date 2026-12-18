# 501i Fluids Pipe (TL) — 분할 관 (1차)

## 목표

Simscape Fluids `Pipe (TL)`을 Nuri `FluidsPipeTL`로 만든다. 1차는 강체 벽, 압축성, Haaland 마찰 (추가 길이),
Gnielinski 열전달, 단면 6종, 분할 N개, 유체 관성이다.

## 식 출처

- 문서 (mathworks.com Pipe (TL))는 분할의 연결과 열 포트 분배를 쓰지 않는다. 원본은 암호화 .sscp다.
- PC Simscape 시험 (`benchmarks/matlab/simscape_lib_fluid_systems_tl_pipe_probe.m`, 2026-12-18):
  059b 시험 모델 P1의 관 1을 Fluids Pipe (TL)로 바꿔 분할 1, 3으로 풀었다.
  분할 N은 Foundation Pipe (TL) N개 (길이 L/N, 추가 길이 L_add/N, 같은 열 포트)를 이은 것과 1e-8 안에서 같다.
  분할 1은 Foundation 관 1과 같다.
- 그래서 분할 i는 `PipeTL` (059b, 독립 기준해와 Simscape로 검증됨)이고 분할 사이에는 열액체 안쪽 마디가 있다.

## 구현

- `packages/NuriNetwork/src/lib_fluid_systems/tl_pipe.jl`: `FluidsPipeTL`, `add_component!(network, name, pipe, a, b, h)`.
  분할 부품 이름은 `name/1 … name/N`, 안쪽 마디는 `name/s1 … name/s(N−1)`이다.
- 층류 계수: 원 64, 직사각형은 501h 측정값 (`fluids_pipe_shape_factor`), 나머지는 shape_factor.

## 다음 (501j)

높이 차, 표·공칭 마찰, 손실 계수, Dittus-Boelter·공칭·Colburn·Nu 표 열전달, 유연 벽, 압축성 없음.
이 선택지는 `PipeTL`에 없으므로 분할 부품을 따로 만들어야 한다. CLI 등록은 공통 등록 PR 뒤에 한다.

## 합격 기준

- 매개변수 검사, 분할 길이·추가 길이, 단면, 안쪽 마디 (단위 시험).
- T1, T3이 손으로 이은 Foundation 관 회로와 1e-12 안에서 같다 (세 풀이기).
- T1, T3이 Simscape 기록과 5e-8 안에서 같다 (BDF rtol 1e-10).
