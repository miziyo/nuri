# 311c Busbar, Busbar (DC), Cable and Connectors

| Simscape 블록 | Nuri | 포트 |
|---|---|---|
| Busbar | `BusbarThreePhase` | (a, b, c) × 연결 1~4 |
| Busbar (DC) | `BusbarDC` | (+, −) × 연결 1~4 |
| Cable and Connectors | `CableAndConnectors` | In₁…In_N, Out₁…Out_N |

## 식 출처

MathWorks 문서 (busbar, busbardc, cableandconnectors).

## 식

- Busbar 두 종: 연결 k ≥ 2의 각 단자를 연결 1의 같은 단자에 0 Ω으로 잇는다. 측정 포트는 없다.
- 도체: δ = 1/√(π μ σ f) (r ≥ δ), 아니면 δ = r. R = ρ L/(π (r² − (r − δ)²)). Y = 1/(1 + r √(π/4 μ σ f)),
  L = (μ₀/2π) L (ln(2L/r) − Y). f는 표피 효과가 있으면 정격 주파수, 없으면 0.
- 연결자: 핀마다 접점 저항 R_c, 핀 쌍마다 누설 G. AWG 지름 0.127 mm × 92^((36 − n)/39).

## 시험 모델 (`benchmarks/lib_electrical/connectors_fixtures.jl`)

B1 3상 원천 → Busbar 연결 3개 (RL 부하, R 부하). D1 직류 원천 → Busbar (DC) 연결 3개 (−가 떨어진 마디).
C1 도체 3개 케이블 (AWG 10, 20 m, 인덕턴스, 핀 누설 1e-3 S).

## 합격 기준

- 기준해 (연결표 + 행렬 지수) 대비: DOPRI5 2e-10, BDF 1.5e-9 (rtol 1e-10).
- 케이스 파일 type `busbar_three_phase`, `busbar_dc`, `cable_and_connectors`.
