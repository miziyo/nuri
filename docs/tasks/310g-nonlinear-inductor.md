# 310g Electrical Nonlinear Inductor

| Simscape 블록 | Nuri | 포트 |
|---|---|---|
| Nonlinear Inductor | `NonlinearInductor` | +, − |

## 식 (MathWorks 문서)

- i = i_L + G_p v, v = N_w dΦ/dt.
- Single inductance: Φ = (L/N_w) i_L.
- Single saturation point: Φ = (L/N_w) i_L (포화 전), Φ = (L_sat/N_w) i_L ± Φ_off (포화 뒤).
- Flux-current 표: Φ = f(i_L). B-H 표: Φ = B A_e, B = f(H), H = N_w i_L/l_e. 양수 자료는 원점 대칭으로 음수를 만든다.

## 가정 (문서에 없음)

- Φ_off = Φ_sat (1 − L_sat/L) (두 직선이 Φ_sat에서 이어짐).
- 표 밖은 끝 구간 기울기로 늘린다.
- 상태는 자속 Φ이고 i_L(Φ)는 표의 두 열을 바꾼 선형 보간이다 (단조 표에서 정확한 역함수).

빠진 선택지: Jiles-Atherton 히스테리시스, Smooth 보간.

## 시험 모델 (`benchmarks/lib_electrical/nonlinear_inductor_fixtures.jl`)

사인 전압 → 1 Ω → 인덕터. N1 선형, N2 포화점, N3 자속-전류 표 (처음 전류 0.5 A), N4 B-H 표. 포화 영역을 지나는 진폭.
기준해는 정방향 Φ(i) 식을 이분법으로 풀어 DOPRI5 (rtol 1e-12)로 적분한다.

## 합격 기준

- DOPRI5와 BDF (rtol 1e-10, atol 1e-17)가 기준해와 상대 오차 1e-8 안.
