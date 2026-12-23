# 311q Three-Winding Transformer (Three-Phase)

| Simscape 블록 | Nuri | 포트 | 입력 |
|---|---|---|---|
| Three-Winding Transformer (Three-Phase) | `ThreeWindingTransformerThreePhase` | a1, b1, c1, (n1), a2, b2, c2, (n2), a3, b3, c3, (n3) | 없음 |

`src/lib_electrical/transformers_three_phase.jl` (311p와 같은 파일, 공통 `ee_transformer_parts`). 케이스 파일 type
`three_winding_transformer_three_phase`.

## 식 출처

MathWorks 문서 (threewindingtransformerthreephase)의 자기 회로 식: R = n₁²/L_m, R_0 = (1/3) n₁²/(L_0 − L_p) (3다리),
R_l1 = n₁²/L_p, R_l2 = n₂²/L_s1, R_l3 = n₃²/L_s2, 맴돌이 G = n₁²/R_m, 5다리 R_0 = R. 311p 2권선과 같은 꼴이다.
다리마다 T → 1차 → m → 첫 2차 → l → 둘째 2차 → s → R → (맴돌이 고리) → 아래 요크. 5다리 + R_m의 귀환 다리 고리도 311p와 같다.

## 가정 (Simscape 비교로 확인할 것)

- 누설 가지 연결: 문서의 회로 그림을 읽지 못했다. 2권선처럼 R_lj를 권선 j 변환기와 병렬로 둔 사슬 꼴로 가정했다.
  이 꼴에서 1차–3차 누설은 세 누설의 직렬이 된다. 다른 꼴 (예: 별 꼴)이면 2차·3차 부하 분담이 달라진다.
- 권선 수, pu 기준 (권선마다 자기 기준 임피던스), Δ 방향은 311p에서 확인된 규칙을 따른다.
- 포화 (표)는 없다.

## 시험 모델 (`benchmarks/lib_electrical/three_winding_transformer_fixtures.jl`)

10 kVA, 60 Hz, 400 V / 200 V / 100 V, 누설 0.02 pu (세 권선), L_m 50 pu, R_m 100 pu, 저항 0.01 pu, 영상 0.5 pu.
W1 Yg–Yg–Yg 3다리, W2 Yg–Yg–Δ1 5다리, W3 Yg–Δ11–Yg 3다리. 2차·3차 상마다 불평형 접지 부하.
기록: 1차 선전류 3개, 2차 상 전압 3개, 3차 상 전압 3개.

## 합격 기준

- 자기 회로에서 수치로 세운 권선 인덕턴스 행렬의 상미분 방정식 (영공간을 뺀 좌표, DOPRI5 rtol 1e-12) 대비 1e-7.
- Simscape 기록이 오면 비교 (지금 한계 1e-4).
