# 503 — 고정 용량 펌프·모터 (IL)

작업 503 (펌프·모터)의 첫 묶음이다. 규칙은 [docs/lanes/README.md](../lanes/README.md)를 따른다.

## 식의 출처

원본 `.ssc`는 암호화 파일이다. MathWorks 문서 (Fixed-Displacement Pump (IL), Fixed-Displacement Motor (IL))의 식을 쓴다.

## 블록

| Simscape 블록 | Nuri 타입 | 포트 | 입력 |
|---|---|---|---|
| Fixed-Displacement Pump (IL) | `FixedDisplacementPumpIL` | A, B (IL), R, C (회전) | 입력 효율 EV, EM 또는 입력 손실 LV, LM |
| Fixed-Displacement Motor (IL) | `FixedDisplacementMotorIL` | A, B (IL), R, C (회전) | 같음 |

- 상태와 내부 미지수가 없다. ṁ와 τ는 p_A, p_B, ω_R − ω_C와 입력의 명시 함수다.
- 펌프 Δp = p_B − p_A, 모터 Δp = p_A − p_B. ρ̄ = (ρ(p_A) + ρ(p_B))/2.
- 이상값 ṁ_i = ρ̄ D ω, τ_i = D Δp. 펌프 ṁ = ṁ_i − ṁ_leak, τ = τ_i + τ_fr. 모터 ṁ = ṁ_i + ṁ_leak, τ = τ_i − τ_fr.
- 손실 5방식: 해석, 표 효율, 표 손실, 입력 효율, 입력 손실. 식은 `displacement_machine_flows` docstring에 있다.
- 효율 방식의 암시 식 (ṁ_leak가 ṁ에, τ_fr가 τ에 걸림)은 선형이라 닫힌 꼴로 푼다.

## 추정 (문서에 식이 없음)

| 항목 | Nuri |
|---|---|
| 표의 4사분면 확장 | 표 축은 양수만 받는다. 효율 표는 Δp, ω 모두 짝함수, 누설 표는 Δp에 홀함수, 마찰 손실 표는 ω에 홀함수 (거울상 격자의 선형 보간: 첫 격자값보다 작으면 0을 지나는 직선). 누설·마찰은 Simscape 대조로 확인 (2026-12-18) |
| 표 밖 | 가장 가까운 값 연장 |
| 효율 자르기 | 표와 입력 효율 모두 (최소, 최대)로 자른다 |
| 입력 손실 LV, LM | 크기로 보고 부호는 tanh(4Δp/Δp_th), tanh(4ω/ω_th)가 정한다 |

## 하지 않은 것

고장 (fault) 매개변수, 운전 범위·모드 경고, 모터의 토크-속도 표 방식 (6번째 방식).

## 시험 모델

- M1: 펌프 5개 (손실 방식마다 하나). 축 각속도 ω(t) = 150 sin 2πt + 60 rad/s (역회전 구간 있음). B는 층류 누설 (d 3 mm, L 0.5 m)로 3 MPa 저장조에 돌아간다. 출력: 펌프마다 ṁ_A, 축 토크.
- M2: 모터 5개. 입구 압력 p(t) = 2.5 sin 2πt + 3 MPa, 출구 3 MPa (역압 구간 있음). 축에 관성 1e-3 kg·m², 감쇠 0.05 N·m·s/rad. 출력: 모터마다 ṁ_A, ω, θ.
- 독립 기준해: 표 효율 방식은 암시 식을 이분법으로 푼다. 표는 거울상 격자를 만들어 보간한다. M1은 B 압력을 이분법, M2는 DOPRI5 (rtol 1e-12).
