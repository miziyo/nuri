# 309a Electrical Center-Tapped Transformer, Transmission Line (집중 정수)

| Simscape 블록 | Nuri | 포트 |
|---|---|---|
| Center-Tapped Transformer | `CenterTappedTransformer(modeling=:ideal / :non_ideal)` (합성) | 1+, 1−, 2+, 2−, c |
| Transmission Line | `TransmissionLine(model=:pi_section / :l_section)` (합성) | p1, n1, p2, n2 |

공통 부품: `IdealMultiWindingTransformer` (권선 m개 이상 변압기), `ElectricalShort` (합성 안의 0 Ω 연결).

## 식 (MathWorks 문서)

- Center-Tapped: 자기 등가 회로 R₁ = n²/L₁, R = n²/L_m, L_eddy = n²/R_m, R₂ = ((1 − T)² + T²)/L₂,
  R_w2p = R_w2 (1 − T), R_w2n = R_w2 T. 전기 등가 회로로 바꾸면 1차 R_w1 + L₁, 철심 L_m ∥ R_m, 이상 변압기
  n : (1 − T) : T, 2차 위쪽 R_w2p + L₂ (1 − T)²/((1 − T)² + T²), 아래쪽 R_w2n + L₂ T²/((1 − T)² + T²).
- Transmission Line: L = C Z₀² (식 3). L 구간은 직렬 r, l 다음 c ∥ g, π 구간은 양 끝 c/2 ∥ g/2.

## 가정 (문서에 없음)

- Center-Tapped: 2차 두 쪽은 각자 자기 저항 R₂의 누설 경로를 가진다 (위 식의 누설 나눔). 2+ 쪽 반이 (1 − T)다.
- Transmission Line: 구간 값은 r = R LEN/N, l = L LEN/N, c = C LEN/N, g = G LEN/N. π 구간 이웃의 반쪽 용량은 한
  축전기로 합친다. 축전기는 Foundation `Capacitor` (직렬 저항 1e-6 Ω). 차폐 n1, n2는 0 Ω으로 잇는다.

빠진 선택지: Transmission Line 지연 기반 (무손실·손실)과 분포 정수 모델 (회로망 부품은 지연을 다루지 못함).
기본 Model Type이 지연 기반이므로 Nuri 기본값 (:pi_section)과 다르다.

## 시험 모델 (`benchmarks/lib_electrical/transformers_lines_fixtures.jl`)

T1 이상 (n 2, T 0.4), T2 비이상 (기본값), 60 Hz 10 V, 2차 부하 20 Ω, 30 Ω. L1 L 구간 3개, L2 π 구간 2개
(Z₀ 40 Ω, C 1 µF/m, R 0.5 Ω/m, G 1e-4 S/m, 2 m), 1 kHz 원천 + 10 Ω, 60 Ω 부하. 기준해는 손으로 쓴 선형 상태
방정식의 행렬 지수 함수다.

## 합격 기준

- DOPRI5와 BDF (rtol 1e-10)가 기준해와 상대 오차 1e-8 안.
- 단위 시험: 누설 나눔, 구간 값, 병렬 소자 수, 등록, 기준해.
