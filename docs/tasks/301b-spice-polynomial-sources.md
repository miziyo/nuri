# 301b SPICE 다항식 제어 원천

같은 다항식 식을 쓰는 SPICE 제어 원천 8개 (PVCVS, PVCCS, PCCVS, PCCCS와 각 2 판)를 `PolynomialControlledSource` 하나로 묶었다.

## 식

- 포트: (in1+, in1−, [in2+, in2−,] out+, out−).
- 제어값 xₖ: 전압 제어는 단자쌍 전압, 전류 제어는 단락 (v = 0)으로 흐르는 전류.
- 출력 y = Σⱼ pⱼ x₁^aⱼ x₂^bⱼ. 항 순서는 SPICE POLY: 1, x₁, x₂, x₁², x₁x₂, x₂², x₁³, … (제어 하나면 1, x, x², …).
- 전압 출력은 v_out = y, 전류 출력은 out−에서 들어가 out+로 나가는 i_out = y.

## 식의 출처

SPICE 3 POLY 정의와 Simscape Electrical 문서 설명. 블록 원본은 암호화된 `.sscp`라 읽을 수 없다.

## 시험 모델 Q1 (`benchmarks/lib_electrical/polynomial_sources_fixtures.jl`)

8개 원천에 사인 제어 전압 (또는 2 Ω으로 만든 제어 전류)을 걸고 1 Ω 부하 전압을 기록한다. 기준해는 따로 전개한 다항식이다.

## 합격 기준

- DOPRI5와 BDF (rtol 1e-10)의 결과가 기준해와 상대 오차 1e-12 안에 든다.
- 기울기 ∂y/∂xₖ가 손으로 미분한 값과 맞는다.
