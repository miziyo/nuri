# 311s Zigzag-Delta-Wye Transformer

| Simscape 블록 | Nuri | 포트 | 입력 |
|---|---|---|---|
| Zigzag-Delta-Wye Transformer | `ZigzagDeltaWyeTransformer` | a1, b1, c1, (a1i, b1i, c1i), (a2, b2, c2), (a3, b3, c3, n3) | 없음 |

`src/lib_electrical/zigzag_transformer.jl` (합성 부품). 케이스 파일 type `zigzag_delta_wye_transformer`.

## 식 출처

MathWorks 문서에는 매개변수만 있다. 구조는 PC Simscape (R2026a) 단자 어드미턴스 측정 (10가지 설정, 60·600 Hz)으로
정했고, 기준해 모델의 행렬이 측정과 3e-12로 맞는다.

- V_f = V₁/√3, φ = 위상 이동. N₁ = (2/√3) V_f sin(60° − |φ|), N₂ = (2/√3) V_f sin|φ|. φ = −60°는 −59.9°로.
- 상 k: 단자 → 다리 k의 N₁ (+) → 옆 다리의 N₂ (−) → 중성점 (내부, 또는 1i 포트). 옆 다리: φ < 0이면 k+1, φ > 0이면 k−1.
- pu 기준: Z_b1 = V₁²/S, Z_b2 = 3V₂²/S (Δ, 권수 V₂), Z_b3 = V₃²/S (Y, 권수 V₃/√3). L_m, R_m은 Z_b1 기준.
- 1차 저항은 N₁ : N₂, 1차 누설은 N₁² : N₂²로 나눈다. 누설은 권선마다 병렬.
- 다리 사슬: N₁ → 옆 상의 N₂ → Δ → Y → R = N_m²/L_m → 맴돌이 (G = N_m²/R_m) → 아래 요크. N_m = N₁ (φ < 0), N₁ + N₂ (φ > 0).
- 영상 가지: 위 요크 → 아래 요크, 다리와 같은 R과 맴돌이 고리 (X₀ 매개변수 없음).
- Δ1: a2–b2, b2–c2, c2–a2, Δ11: a2–c2, b2–a2, c2–b2. 포트 순서: ~1, (~1i), (~2), (~3, n3).
- Simscape 기본 2차는 Wye and Delta (R2026a 측정, 문서는 Delta로 적음).

## Simscape 쪽 제약 (PC 보고)

누설과 R_m을 함께 켜면 Simscape가 수치로 멈춘다 (수동 회로라 블록 수치 문제로 봄). 그래서 측정은 LX (누설 + L_m)와
RX (R_m + L_m)로 나눴다. 시간 사례 Z1·Z3 (모두 포함)은 기준해로만 확인한다.

## 시험 모델 (`benchmarks/lib_electrical/zigzag_transformer_fixtures.jl`)

10 kVA, 60 Hz, 400 / 200 / 100 V. Z1 Y와 Δ (Δ1, −7.5°, 모두 포함), Z2 Y와 Δ (Δ11, +7.5°, 누설 + L_m),
Z3 Δ만 (−30°, 모두 포함, 열린 끝 1i를 저항 접지). 기록: 1차 선전류 3개, Δ·Y 단자 전압.

## 합격 기준

- 기준해 (자기 회로 + 마디 접속 행렬 DAE를 영공간 좌표로, DOPRI5 rtol 1e-12) 대비 1e-7.
- 기준해 모델의 단자 어드미턴스 대 Simscape 측정 1e-10.
