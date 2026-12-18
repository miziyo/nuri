# 320d 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_electrical/fuel_cell.jl`: `FuelCellEquivalentCircuit`와 보조 식
  (`fuel_cell_lambda_from_humidity`, `fuel_cell_conductivity_S_m`, `fuel_cell_overpotential_V`,
  `fuel_cell_membrane_resistance_Ohm`, `fuel_cell_diffusion_m2_s`, `fuel_cell_drag_coefficient`).
- `case_registry_320d.jl`: 케이스 파일 type `fuel_cell_equivalent_circuit`.
- `benchmarks/lib_electrical/fuel_cell_fixtures.jl`, `bench_fuel_cell.jl`: F1~F3.
- `packages/NuriNetwork/test/lib_electrical/fuel_cell.jl`.
- 재고표: batt_lib Battery, Battery (Table-Based)는 batt_lib에 파일이 없어 ee_lib 302b, 310j 구현을 가리킨다.

## 테스트 결과

단위 시험 26개 통과. 기준해 상대 오차: DOPRI5 1.7e-11~3.6e-11, BDF 4.6e-10~5.1e-10.

## 명세와 다른 점

- Simscape는 I ≤ I₀에서 오류로 멈춘다. Nuri는 η = b (I/I₀ − 1)로 이어 (값과 기울기 연속) 계속 푼다.
- 이상 다이오드 (I ≤ 0에서 차단)와 단자 전압 범위 경고는 넣지 않았다. 둘 다 I > I₀ 영역에서는 결과를 바꾸지 않는다.
- 출력은 Simscape에 없는 관측용 신호 [I, R_mem, λ₁…λ_N]다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| F2, F3 첫 실행 실패 | 회로망 입력 순서는 부품 추가 순서인데 원천 전류를 먼저 이었음 | 셀 입력 다음에 원천 전류를 이음 | 해결 |

## 질문

없음
