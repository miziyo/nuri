# 310v Load Flow Source

| Simscape 블록 | Nuri | 포트 |
|---|---|---|
| Load Flow Source | `LoadFlowSource` (`ThreePhaseVoltageSource` 틀) | a, b, c, n |

## 식 출처

MathWorks 문서 (loadflowsource). 문서는 시간 영역 식을 쓰지 않는다. Y 결선 3상 전압원이고, 임피던스가 없으면 크기를
지키는 이상 원천이라고 쓴다.

## 식

- v_k = √2 (u V_rated/√3) sin(2π f t + φ + θ_k).
- Swing: u = 단자 전압 pu, φ = 0, 임피던스 없음. 직렬 임피던스 원천: u = 원천 전압 pu, φ = 원천 위상, R·L·G는
  Voltage Source (Three-Phase)와 같다.
- PV, PQ는 load-flow 초기화가 필요해서 만들지 않는다 (ArgumentError).

## 시험 모델 (`benchmarks/lib_electrical/load_flow_source_fixtures.jl`)

3상 RL 부하. W1 Swing 1.02 pu, Z1 직렬 임피던스 원천 0.98 pu, 20°, X/R 임피던스.

## 합격 기준

- DOPRI5와 BDF (rtol 1e-10)가 따로 쓴 기준해와 상대 오차 1e-9 안.
- 케이스 파일 type `load_flow_source`.
