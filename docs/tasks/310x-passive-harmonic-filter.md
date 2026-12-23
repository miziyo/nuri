# 310x Passive Harmonic Filter (Three-Phase)

| Simscape 블록 | Nuri | 포트 |
|---|---|---|
| Passive Harmonic Filter (Three-Phase) | `PassiveHarmonicFilterThreePhase` (조립 블록) | a, b, c (Y 중성점 포트면 n 추가) |

## 식 출처

MathWorks 문서 (passiveharmonicfilterthreephase). 회로 그림은 이미지라 읽지 못해서, 가지 배치는 식 (Q_f 정의)에서
정했다.

## 식

- 가지 전압 V: Y 결선 V_LL/√3, 델타 V_LL. 가지 정격 무효 전력 Q_r = Q/3. ω₀ = 2π f₀.
- 단일 동조 (R — L — C 직렬): C = Q_r/(ω₀V²)(n²−1)/n², L = 1/(C(nω₀)²), R = 1/(ω₀ C Q_f).
- 2차 고역 (C — (R ∥ L)): C, L은 같고 R = nω₀ L Q_f.
- 이중 동조 (L — C — (R ∥ L₂ ∥ C₂)): C = Q_r/(2ω₀V²)[(n₁²−1)/n₁² + (n₂²−1)/n₂²], L = 2V²/(Q_r ω₀ (n₁²+n₂²−2)),
  f_s = 1/(2π√(LC)), f_p = f₁f₂/f_s, L₂ = (1−f₁²/f_s²)(1−f₁²/f_p²)/(C(2πf₁)²), C₂ = 1/(L₂(2πf_p)²), R = 2π√(f₁f₂) L₂ Q_f.
- 결선: Y 떠 있는 중성점, Y 중성점 포트, Y 접지 중성점, 델타.
- 소자 기생 값: 용량 직렬 R 1e-6 Ω, 인덕터 병렬 G 1e-9 S (Nuri `Capacitor`, `Inductor` 기본값, 키워드로 바꿈).

## 시험 모델 (`benchmarks/lib_electrical/passive_harmonic_filter_fixtures.jl`)

4160 V, 60 Hz 원천 (5·7·11차 고조파 4 %, 직렬 0.05 Ω + 1 mH, 누설 1e-4 S) → 필터 1 MVA. S1 단일 동조 Y 떠 있음,
D1 이중 동조 델타, H1 2차 고역 Y 접지, N1 단일 동조 Y 중성점 포트 + 2 Ω. 기생 값은 1e-3 Ω, 1e-6 S.

## 합격 기준

- 기준해 (따로 쓴 R·L·C 연결표, 행렬 지수) 대비 상대 오차: DOPRI5 5e-7, BDF 2e-7 (rtol 1e-10).
- 케이스 파일 type `passive_harmonic_filter_three_phase`.
