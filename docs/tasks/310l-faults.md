# 310l Electrical Fault, Fault (Three-Phase)

| Simscape 블록 | Nuri | 포트 | 입력 | 출력 |
|---|---|---|---|---|
| Fault | `Fault` | +, − | F (외부 조건) | X |
| Fault (Three-Phase) | `FaultThreePhase` | a, b, c, g | F (외부 조건) | X |

## 식 (MathWorks 문서)

- Fault: 고장이면 R_f (기본 1e-3 Ω), 아니면 R_u (기본 Inf, 열림). 바뀜은 즉시.
- Fault (Three-Phase): 별 (Y) 회로. 고장 상은 R_pn, 다른 상은 1/G_pn. 중성점–기준점은 접지 고장이면 R_ng, 아니면 Inf.
- 시간 조건: t_start ≤ t < t_start + duration. 외부 조건: F > 문턱 (또는 <). 풀림 선택지가 없으면 외부 고장은 유지.

## 가정

- 3상의 기준점은 포트 g로 내놓는다 (Simscape는 내부 기준점). 보통 "ground"에 잇는다.
- 3상 접지 가지는 고장 전에는 연다 (G_g = 0).
- 시간·외부 조건은 OR로 합친다.
- 행동 조건 (범위 밖 지속 시간)은 시간 기록 상태가 되돌림을 요구해 빼었다.

## 시험 모델 (`benchmarks/lib_electrical/faults_fixtures.jl`)

F1 단상 시간 조건, F2 3상 a-b-g 외부 조건 (풀림), F3 3상 a-b-c 외부 조건 (유지). 기준해는 선 전류 상태 식과
마디 전압 선형 방정식 (중성점 소거)을 따로 쓰고, 고장 시각을 구간 끝으로 DOPRI5 rtol 1e-12로 푼 것이다.

## 합격 기준

- DOPRI5와 BDF (rtol 1e-10)가 기준해와 상대 오차 1e-8 안.
