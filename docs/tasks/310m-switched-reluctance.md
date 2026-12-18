# 310m Electrical Switched Reluctance Machine

| Simscape 블록 | Nuri | 포트 |
|---|---|---|
| Switched Reluctance Machine | `SwitchedReluctanceMachine(; phases=3)` | a1, b1, c1, a2, b2, c2, R, C |
| Switched Reluctance Machine (Multi-Phase) | `SwitchedReluctanceMachine(; phases=4..6)` | a1…, a2…, R, C |

## 식 (MathWorks 문서, 매개변수 방식)

- λ = λ_sat (1 − exp(−i f(θ))), f = a + b cos(N_r θ), a = (L_max + L_min)/(2λ_sat), b = (L_max − L_min)/(2λ_sat).
- v = R i + dλ/dt, T_ph = ∫₀ⁱ ∂λ/∂θ di, J dω/dt = T − T_L − B ω.
- θ_st = 2π/(N N_r). θ = 0에서 a 상 정렬. 회전자 극 기본 3상 4, 다상 8.

## 가정

- 상 k의 각은 θ − (k − 1) θ_st다 (문서에 상 순서 식이 없다).
- 음 전류는 λ(−i) = −λ(i)로 확장한다.
- 상태는 쇄교 자속이고 전류는 닫힌 역함수로 구한다.
- 기하·표 방식, 철손, 열 포트는 없다.

## 시험 모델 (`benchmarks/lib_electrical/switched_reluctance_fixtures.jl`)

S1 3상 (DC, 사인, 저항), S2 4상 사인, S3 5상 (사인과 저항). 기준해는 전류 상태 식 (L_t di/dt)과 수치 적분 토크
(Gauss-Legendre 20점)를 따로 써서 DOPRI5 rtol 1e-12로 푼 것이다.

## 합격 기준

- DOPRI5와 BDF (rtol 1e-10)가 기준해와 상대 오차 5e-8 안.
