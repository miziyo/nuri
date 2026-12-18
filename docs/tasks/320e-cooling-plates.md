# 320e 냉각판 (Edge Cooling, Parallel Channels, U-shaped Channels)

| Simscape 블록 | Nuri | 포트 (마디) | 출력 (sensors=true) |
|---|---|---|---|
| Edge Cooling | `BatteryCoolingPlate(; kind=:edge)` | fluid_in, fluid_out, 면 1 셀 (, 면 2 셀) | 판 요소 온도, dT, dP |
| Parallel Channels | `BatteryCoolingPlate(; kind=:parallel)` | 같음 | 같음 |
| U-shaped Channels | `BatteryCoolingPlate(; kind=:flat)` | 같음 | 같음 |

## 식 출처

PC의 batt_lib 원본 (판 시트, 냉각판 3종, 보조 함수)을 제 말로 옮긴 명세와 연결표 (원본 코드는 저장소에 넣지 않는다).

## 식

- 판 n_x × n_y, X_max = max(c_x + d_x/2), Δx = X_max/n_x (Y도 같음), j = i_x + (i_y − 1) n_x.
- 시트 두께 t_s = t (한 면) 또는 t/2 (두 면). 요소 질량 Δx Δy t_s ρ.
- 이웃 요소 전도 G = k Δx Δy / t_s (원본 그대로, 면내 기하 식 k Δy t_s/Δx와 다르다).
- 셀–판 R = t_s/(Δx Δy k), 무게 w_ij = min(1, 겹침/(Δx Δy)). 셀 면은 중심 ± 크기/2, 음수 모서리는 0으로 옮김.
- Edge 두 면: 같은 요소의 시트 사이 G₁₂ = k Δx Δy/(t/2). 관이 붙은 요소는 두 시트가 한 마디.
- 채널은 Foundation `PipeTL`. 연결표는 `cooling_pipe_layout`의 docstring과 같다.

## 시험 모델 (`benchmarks/lib_electrical/cooling_plates_fixtures.jl`)

셀 하나 (0.1 × 0.1 m, 20 W), 물 2e-3 kg/s. Q1 Edge (alongX0), Q2 Parallel 두 면, Q3 U자.
기준 망은 PC 명세의 연결표를 글자 그대로 적어 기본 부품으로 손수 짓는다.

## 합격 기준

- BDF (rtol 1e-8)에서 조립 블록과 기준 망의 출력이 상대 오차 1e-9 안.
