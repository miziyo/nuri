# 311p Two-Winding Transformer (Three-Phase)

| Simscape 블록 | Nuri | 포트 | 입력 |
|---|---|---|---|
| Two-Winding Transformer (Three-Phase) | `TwoWindingTransformerThreePhase` | a1, b1, c1, (n1), a2, b2, c2, (n2) | 없음 |

`src/lib_electrical/transformers_three_phase.jl` (합성 부품). 케이스 파일 type `two_winding_transformer_three_phase`.

## 식 출처

MathWorks 문서 (twowindingtransformerthreephase)의 자기 회로를 글로 따랐다. 상마다 다리 하나:
위 요크 T → 1차 권선 변환기 → m → 2차 권선 변환기 → l → 자화 릴럭턴스 R = n₁²/L_m → 맴돌이 고리 G = n₁²/R_m → 아래 요크.
누설 릴럭턴스 R_l1 = n₁²/L_p (1차 변환기와 병렬), R_l2 = n₂²/L_s (2차와 병렬). 영상 경로 T → 아래 요크
R_0 = (1/3) n₁²/(L_0 − L_p) (3다리), R_0 = n₁²/L_m (5다리). 5다리에 R_m이 있으면 귀환 다리에도 같은 맴돌이 고리
(G = n₁²/R_m)가 R_0와 직렬로 있다 (문서에 없음, PC Simscape 비교로 찾아 고침). 권선 수 n = 권선 정격 전압 (Y: V/√3, Δ: V),
기준 임피던스 Z_b = V_w²/(S/3), L = x Z_b/ω. "Exclude"는 그 가지를 뺀다 (L_m 제외는 R = 0).

## 가정과 확인 (PC Simscape 비교로 모두 확인됨)

- 권선 수 = 권선 정격 전압. Simscape 내부 권선 수는 다르지만 비가 같아 단자 값은 같다.
- Δ1은 권선 k가 상 k → 다음 상, Δ11은 상 k → 앞 상 (Y보다 30° 늦음/빠름이 되는 연결).
- L_m, L_p, R_m, L_0은 1차 기준 pu, L_s는 2차 기준 pu.
- 포화 (표), 시험 자료 매개변수화는 없다.

## 시험 모델 (`benchmarks/lib_electrical/two_winding_transformer_fixtures.jl`)

10 kVA, 60 Hz, 400 V / 200 V. X1 Yg–Yg 3다리 모두 포함 불평형 부하, X2 Δ1–Yg 기본값 (이상 변압기) 평형 부하,
X3 Yg–Δ11 5다리 모두 포함 불평형 부하, X4 = X1의 5다리판 (영상 자속이 귀환 다리 고리를 지남). 기록: 1차 선전류 3개, 2차 상 전압 3개.

## 합격 기준

- X1·X3·X4: 자기 회로에서 수치로 세운 권선 인덕턴스 행렬의 상미분 방정식 (DOPRI5 rtol 1e-12) 대비 1e-7.
- X2: 닫힌 식 대비 같은 한계 (관측 2.7e-15).
- Simscape (R2026a) 기록 대비 1e-7 (기준해와 Simscape 차이 X1 3.8e-10, X2 4.5e-15, X3 1.7e-8, X4 2.8e-10).
  PC가 다른 결선 (1차 Δ11, 2차 Δ1, 떠 있는 Y)과 Exclude 조합 9가지도 2.5e-7 안에서 확인했다. 중성점 포트는 미확인.
