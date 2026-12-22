# 310z Piezo Stack

| Simscape 블록 | Nuri | 포트 |
|---|---|---|
| Piezo Stack | `PiezoStack` (조립 블록: `PiezoStackCore` + 질량 + 감쇠) | +, −, C, R |

## 식 출처

MathWorks 문서 (piezostack): 1차원 구성식 S = s^E T + d E, D = d T + ε^T E, 질량·감쇠 규칙, 부호 (양 전압 → C에서 R로
양 변위). 집중 계수는 구성식을 층 N개 적층 (전기 병렬, 기계 직렬)으로 묶어 유도했다.

## 식

- 재료 값: L = N t, k = A/(s L), α = A d/(s t), C_T = N ε A/t.
- 데이터시트: k = F_b/x₀, α = F_b/V₀, C_T = 주어진 용량.
- C_S = C_T − α²/k. i = α u + C_S dv/dt, R이 받는 힘 k x − α v (x = R − C 변위, u = dx/dt).
- 질량 (R에): f_r 유한이면 M = k/(2π f_r)², 감쇠 (R–C): Q_m 유한이면 b = √(M k)/Q_m.

## 시험 모델 (`benchmarks/lib_electrical/piezo_stack_fixtures.jl`)

사인 전압원 + 직렬 10 Ω → 압전, R에 부하 스프링 (D1은 부하 질량도). D1 데이터시트 기본값 + f_r 20 kHz, Q_m 10.
M1 재료 기본값 + 질량 5 g, 감쇠 200 N·s/m. 출력 전류, 속도, 위치.

## 합격 기준

- 기준해 대비 상대 오차: DOPRI5 6e-10, BDF 1.2e-8 (rtol 1e-10).
- 정적 자유 변위 = x₀ (데이터시트).
- 케이스 파일 type `piezo_stack`.
