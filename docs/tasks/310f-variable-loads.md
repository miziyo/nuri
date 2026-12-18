# 310f Electrical 3상 가변 부하

| Simscape 블록 | Nuri | 포트 | 입력 |
|---|---|---|---|
| Wye-Connected Variable Load | `VariableLoadThreePhase(; connection=:wye)` | a, b, c, n | P |
| Delta-Connected Variable Load | `VariableLoadThreePhase(; connection=:delta)` | a, b, c | P |
| Wye-Connected Variable Load (lagging) | `VariableLoadLaggingThreePhase` | a, b, c, n | P, Q |

## 식 (MathWorks 문서)

- Y: R = V_rated²/P, Δ: R = 3 V_rated²/P. P < P_min이면 P_min.
- lagging: R = P V²/(P² + Q²), L = Q V²/(2π f (P² + Q²)), L(i) = φ(i)/i이므로 v = d(L i)/dt + R i. 직렬 R-L에 병렬 기생 G.

## 가정

- lagging의 Q도 Q_min 아래이면 Q_min을 쓴다 (문서: 최솟값이 R, L을 양수로 지킨다).
- lagging 처음 자속은 0이다.
- 합성 3상 포트 대신 펼친 포트 (a, b, c, n)를 쓴다.

## 시험 모델 (`benchmarks/lib_electrical/variable_loads_fixtures.jl`)

V1 Y, V2 Δ (닫힌 식), V3 lagging (자속 ODE, DOPRI5 rtol 1e-12). 입력 P는 P_min 아래로 내려가는 구간을 포함한다.

## 합격 기준

- DOPRI5와 BDF (rtol 1e-10)가 기준해와 상대 오차 1e-8 안.
