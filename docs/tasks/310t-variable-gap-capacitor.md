# 310t Variable Gap Capacitor

| Simscape 블록 | Nuri | 포트 |
|---|---|---|
| Variable Gap Capacitor | `VariableGapCapacitor` | +, −, R, C |

## 식 출처

MathWorks 문서 (variablegapcapacitor). 문서는 전류 식, 변위 부호, 힘 방향을 쓰지 않는다 (가정은 보고서).

## 식

- C(x) = ε₀ ε A/(d + x), v₊ − v₋ = Q/C, dQ/dt = i.
- 힘 q = Q²/(2 A ε₀ ε) + E A x/d (R → C, 양수면 판을 당긴다). 진공 (유전체 끔)이면 ε = 1, E = 0.

## 시험 모델 (`benchmarks/lib_electrical/variable_gap_capacitor_fixtures.jl`)

원천 (직류 + 100 Hz 사인) + 저항 + 축전기, 판에 질량·스프링·감쇠기. V1 진공, D1 유전체 (ε 3, E 1e3 Pa), I1 처음 전압.

## 합격 기준

- DOPRI5와 BDF (rtol 1e-10)가 따로 쓴 기준해와 상대 오차 8e-9 안 (D1 BDF는 1.6e-7, 벤치마크 주석).
- 케이스 파일 type `variable_gap_capacitor`.
