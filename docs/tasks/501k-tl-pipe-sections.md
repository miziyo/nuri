# 501k Fluids Pipe (TL) 남은 선택지

## 목표

Simscape Fluids Pipe (TL) (`FluidsPipeTL`)에 501i, 501j에서 빠진 선택지를 모두 넣는다.

- 열전달: Dittus-Boelter, Colburn 표, Nusselt 표, 공칭 (Gnielinski는 501i).
- 단면 모양별 층류 마찰 상수와 층류 Nu (환형, 직사각형, 타원, 이등변 삼각형). 환형 Nu 곱수 0.86 (d_i/d_o)^(−0.16).
- 거칠기 이름 (commercial 1.52e-6, steel 4.6e-5, galvanized 1.52e-4, cast_iron 2.59e-4 m), 기본 commercial.
- 유연한 벽 5방식 (면적, 면적 표, 지름, 선형 탄성, 다중 선형 탄성), 벽 시간 상수, 열팽창.
- 유체 관성과 유연한 벽 (현재 단면 S 사용).
- 압축성 없음 (분할 하나, 숨은 압력 p* 상태).
- 분할마다 시작 압력·온도 (벡터).

## 식

식과 근거는 PC 탐침 보고서 `docs/reports/501k-tl-pipe-probe.md`에 있다. 식은 문서와 압력·온도 강제 기록에서 찾았다.

## 구조

- 기본 (Haaland, Gnielinski, 단단한 벽, 원형)은 Foundation `PipeTL` 그대로다 (501i).
- 마찰 방식·높이만 바꾸면 `FluidsPipeSegmentTL` (501j).
- 다른 열전달, 유연한 벽, 원형이 아닌 층류 값이 필요하면 `FluidsPipeSectionTL` (`FluidsPipeSegmentTL`을 감싼다).
- `dynamic_compressibility=false`이면 `FluidsPipeIncompressibleTL` (분할 하나).

## Simscape와 다른 점 (결정)

Simscape는 방식을 섞으면 대화 상자의 값 몇 개를 무시하고 기본값을 쓴다 (탐침 보고서 "실제로 쓰이는 매개변수" 표).
Nuri는 사용자가 준 값을 그대로 쓴다. 공칭 열전달의 유량은 따로 `heat_nominal_mass_flow_kg_s` (기본 [0.1, 1] kg/s)로 받는다.
Simscape와 같은 결과를 원하면 Simscape가 쓰는 값 (거칠기 15e-6 m 등)을 직접 준다.

압축성 없는 관의 p* 시작값: Simscape는 시작 시각의 p_I다. Nuri는 `initial_pressure_Pa`에서 시작한다.

## 합격 기준

- PC Simscape 동적 기록 K1–K4: ṁ_A, Φ_A, ṁ_B, Q_H, 첫 분할 끝 p, T의 상대 차이가 측정값의 4배 안.
- 열전달 탐침 9개 (Gnielinski 빼고)와 단면 모양 탐침 54개를 식에 기록 값을 넣어 재현.
- 매개변수 검사, 케이스 파일 등록.
