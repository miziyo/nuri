# 310w Transmission Line (Three-Phase)

| Simscape 블록 | Nuri | 포트 |
|---|---|---|
| Transmission Line (Three-Phase) | `TransmissionLineThreePhase` (조립 블록) | a1, b1, c1, a2, b2, c2, g1, g2 |

## 식 출처

MathWorks 문서 (transmissionlinethreephase). 집중 정수 pi 선로를 구간 N개로 나눈다.

## 식

- 구간 길이 ℓ = 길이/N. 직렬: 상마다 자기 R ℓ, L ℓ, 상 사이 상호 R_m ℓ, M ℓ (`CoupledLinesThreePhase`).
- 병렬 누설: 기생 G/N을 직렬 R·L과 병렬로 둔다.
- 구간 양 끝: 대지 용량 C_g ℓ/2 (상 → 대지), 선간 용량 C_l ℓ/2 (ab, bc, ca). 용량마다 직렬 기생 R/N.
  구간 사이 마디는 두 반 용량을 합친다.
- 정상·영상 값: R = (2R1+R0)/3, R_m = (R0−R1)/3, L = (2L1+L0)/3, M = (L0−L1)/3, C_l = (C1−C0)/3, C_g = C0.

## 시험 모델 (`benchmarks/lib_electrical/transmission_line_three_phase_fixtures.jl`)

11 kV, 50 Hz 3상 원천 (직렬 0.5 Ω + 10 mH) → 선로 → 상마다 50 Ω + 0.1 H 부하. 출력은 보내는 끝 상 전류 3개와 받는
끝 a상 전압. P1: 물리 값, 50 km, 구간 3. S1: 정상·영상 값, 80 km, 구간 1.

## 합격 기준

- 기준해 (선형 회로 식, 행렬 지수) 대비 상대 오차: DOPRI5 1e-10, BDF 8e-8 (rtol 1e-10).
- 케이스 파일 type `transmission_line_three_phase`.
