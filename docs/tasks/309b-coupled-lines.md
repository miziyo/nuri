# 309b Electrical Coupled Lines (Pair), Coupled Lines (Three-Phase)

| Simscape 블록 | Nuri | 포트 |
|---|---|---|
| Coupled Lines (Pair) | `CoupledLinesPair(parameterization=:balanced / :general)` | 1+, 1−, 2+, 2− |
| Coupled Lines (Three-Phase) | `CoupledLinesThreePhase(parameterization=:balanced / :general)` | a1, b1, c1, a2, b2, c2 |

## 식 (MathWorks 문서)

    V = R I + L dI/dt,   I_total = I + diag(G) V,   L_m = k √(L_i L_j)

R, L은 대칭 행렬 (대각: 선로 값, 비대각: 상호 값). 공통 부품 `CoupledLines`가 L⁻¹를 만들 때 Cholesky 분해로
양의 정부호 (−√(L_i L_j) < L_m < √(L_i L_j)의 일반형)를 검사한다.

## 가정

- 상태 I는 선로 양 포트로 들어가는 전류, 처음 값 0이다. G는 선로마다 양·음 포트 사이에 있다.
- 3상은 Expanded three-phase ports 순서 (a1, b1, c1, a2, b2, c2)다. 상호 값 순서는 (ab, ac, bc)다.

빠진 선택지: 3상 고장 (Faults, R2025a).

## 시험 모델 (`benchmarks/lib_electrical/coupled_lines_fixtures.jl`)

C1 쌍 (general, 상호 저항 포함), C2 3상 (general, 상호 저항 포함). 선로 1 (a)만 사인 원천 + 10 Ω으로 구동하고
나머지는 부하. 기준해는 손으로 쓴 선형 상태 방정식의 행렬 지수 함수다.

## 합격 기준

- DOPRI5와 BDF (rtol 1e-10)가 기준해와 상대 오차 1e-8 안.
- 단위 시험: 역행렬, 상호 값 배치, 포트 배치, 양의 정부호 검사, 등록, 기준해.
