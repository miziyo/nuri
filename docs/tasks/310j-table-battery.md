# 310j Electrical Battery (Table-Based)

| Simscape 블록 | Nuri | 포트 | 출력 |
|---|---|---|---|
| Battery (Table-Based) (ee_lib Sources) | `TableBattery` | +, − | SOC (`expose_soc`) |

## 식 (MathWorks 문서)

- 단자 전압 v = V₀(SOC) − R₀(SOC) i − Σ v_k (i는 + 단자에서 나가는 방전 전류).
- RC 구간 (0–5개): C_k = τ_k/R_k, 즉 dv_k/dt = (R_k(SOC) i − v_k)/τ_k(SOC).
- SOC = (1/q_nom) ∫ (−i − V₀/R_SD) dt, q_nom = 3600 AH.
- 표는 선형 보간, 보외는 Nearest (기본) 또는 Linear.

## 가정

- 자가 방전 저항은 V₀ 원천 양끝에 있다 (문서 SOC 식이 V/R_SD를 뺀다). 그래서 단자 전류에 나타나지 않는다.
- RC 전압의 처음 값은 0, 처음 SOC 기본값은 1이다.
- 온도 표는 고정 모의 온도에서 온도 방향으로 먼저 보간한다 (이중 선형 보간과 같다). 숫자 벡터 표는 온도와 상관없다.
- 열 포트, 노화, 달력 노화, 보외 Error, 단자 전압 범위 경고는 없다.
- batt_lib (Simscape Battery)의 같은 이름 블록은 Battery 작업 (평문 .ssc 확인 뒤)에서 따로 다룬다.

## 시험 모델 (`benchmarks/lib_electrical/table_battery_fixtures.jl`)

T1 RC 2개 방전 (표 꺾인 점 여럿 지남), T2 온도 표·방향 R₀·자가 방전·선형 보외 (SOC가 1을 넘음), T3 저항 부하.
기준해는 따로 쓴 상태 식을 DOPRI5 rtol 1e-12로 푼 것이다.

## 합격 기준

- DOPRI5와 BDF (rtol 1e-10)가 기준해와 상대 오차 1e-8 안.
