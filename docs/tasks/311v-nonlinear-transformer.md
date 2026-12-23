# 311v Nonlinear Transformer, Three-Winding Nonlinear Transformer

| Simscape 블록 | Nuri | 포트 |
|---|---|---|
| Nonlinear Transformer | `NonlinearTransformer` | 1+, 1−, 2+, 2− |
| Three-Winding Nonlinear Transformer | `ThreeWindingNonlinearTransformer` | 1+, 1−, 2+, 2−, 3+, 3− |

`src/lib_electrical/nonlinear_transformers.jl` (합성 부품). 케이스 파일 type `nonlinear_transformer`,
`three_winding_nonlinear_transformer`. 자화 가지는 310g `NonlinearInductor`를 그대로 쓴다.

## 식 출처

MathWorks 문서에는 등가 회로 그림만 있다. 회로 연결은 PC Simscape (R2026a) 측정으로 정했다
(`benchmarks/matlab/lib_electrical_nonlinear_transformer_probe.m`, PR #191의 커밋):
선형 자화의 단자 어드미턴스 (결합·분리·3권선, 60·600 Hz)와 무부하 시간 기록 (자화 방식마다).

- 분리 (separate): 1+ → R₁ + (L₁ ∥ G₁) → 자화 마디 m → 이상 변압기 N₁:N₂ → R₂ + (L₂ ∥ G₂) → 2+.
- 결합 (combined): R_eq, L_eq, G_eq를 1차 쪽에만 둔다. 2차는 이상 변압기에 바로 이어진다.
- 자화 가지: m과 1− 사이에 R_m ∥ 비선형 인덕터. 1차 권수 기준: e = N₁ dΦ/dt, H = N₁ i_m / l_e.
- 3권선: 분리 방식뿐이다. 이상 변압기 두 개 (N₁:N₂, N₁:N₃)를 자화 마디에 병렬로 둔다.
- 자화 방식 linear, saturation_point, flux_current, bh는 310g와 같은 식 (포화 오프셋, 끝 기울기 연장 확인).

## 미룬 것 (311w)

- 자화 방식 Smooth (makima) 표와 Jiles-Atherton 히스테리시스. PC가 측정한 기록 (`smooth`, `hysteresis*` 사례)은 CSV에 있다.

## 시험 모델 (`benchmarks/lib_electrical/nonlinear_transformer_fixtures.jl`)

1차에 14 V 60 Hz 사인 전압, 분리 R₁ 0.5 Ω, L₁ 2 mH, 나머지 블록 기본값. 무부하 7사례 (PC 기록과 같음)와
부하 사례 2개 (결합 + 400 Ω, 3권선 + 400 Ω·300 Ω). 기록: 1차 전류, 2차 (3차) 전압.

## 합격 기준

- 기준해 (1차 누설 전류·자속·2차 누설 전류의 상미분 방정식, 자화 마디 전압을 선형 식으로 닫음, DOPRI5 rtol 1e-12)
  대비 BDF 5e-7. 열린 권선은 L·G ≈ 1e-13 s라 BDF만 쓴다.
- 등가 회로 어드미턴스 대 Simscape 1e-12 (관측 2.5e-15). 무부하 기록 대 기준해 1e-4 (관측 2.1e-5, 기록 시각이 풀이기 점).
