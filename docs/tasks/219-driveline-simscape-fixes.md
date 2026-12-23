# 219 Driveline: Simscape 직접 비교 차이 고침

## 배경

정확도 점검 (docs/problems/174-pc-driveline-comparison.md, 브랜치 claude/project-thread-3vghyk)에서 Driveline 시험 모델
89개를 PC Simscape R2026a와 비교했다. 79개는 1e-5 안에서 맞았고 10개가 달랐다. 이 작업은 그중 블록 식이 원인인
6개를 고친다. 블록과 기준식 (fixture)을 함께 바꾸고, 그 6개의 Simscape 기록 CSV를 넣는다.

## 바꾼 블록

| 사례 | 블록 | 바꾼 식 | Simscape 오차 (전 → 후) |
|---|---|---|---|
| E4 | `WindTurbine` | 동력 계수 C_P(λ)를 보간한다. V_s² = V² + 0.01², λ = Ω R V/V_s², P = ½ ρ π R² V_s³ C_P, τ = P/√(Ω² + 0.01²) | 5.9e-3 → 6.5e-7 |
| L8 | `TireFrictionParameterized` | 관성을 켜면 A에 바퀴 관성 + 벨트 관성 (`belt_inertia_kg_m2=0.3`) | 0.36 → 2.1e-13 |
| L9 | `ThreeAxleVehicleBody` | 피치 모멘트의 견인력 팔 = h + z. 처음 평형은 `initial_incline_rad`, `initial_traction_N`을 넣어 푼다 | 9.8e-2 → 1.4e-11 |
| C3 | `TorqueConverter` | 임펠러 토크에 tanh((1 − SR)/0.0025)를 곱한다 | 0.23 → 4.6e-8 |
| G5, G6 | `PistonEngine`, `Piston` | 표의 각마다 토크 p A c 팔(θ)을 구해 토크를 보간한다 (압력 보간이 아님) | 0.32, 0.17 → 1.4e-7, 2.0e-8 |

L9의 처음 평형: Simscape는 처음 입력 (경사, 견인력)으로 평형을 스스로 푼다. Nuri 부품은 생성할 때 입력을 모르므로
두 값을 매개변수로 받는다 (기본 0이면 예전과 같다). CLI 키 `initial_incline`, `initial_traction`.

## 남은 차이 (고치지 않음)

| 사례 | 오차 | 원인 | 제안 |
|---|---|---|---|
| C7 기어 변속기 | 3.2e-5 | Simscape 변속기 B 축에 강성 3e5 N·m/rad, 감쇠 3e4 N·m·s/rad가 있다. Nuri는 강체 | 축 유연성 선택지로 더한다 (기본값 논의 필요) |
| R1 케이블 | 0.35 | Simscape 케이블은 질량 모델을 꺼도 숨은 질량 1 kg의 절반이 몸체 끝에 붙는다 | 블록은 그대로. PC에서 케이블 질량 1e-9 kg으로 다시 기록해 비교 |
| T3 4단, T4 6단 | 2.5e-5, 1.8e-5 | 변속 직후 겹쳐 잠긴 클러치의 정지 마찰 나눔이 하나로 정해지지 않아 Nuri가 클러치 하나를 1~3 ms 푼다 | 사건 처리 (겹친 고착 클러치의 우선순위) 조사 |

## 시험

- 벤치: bench_engines E4, bench_loads L8·L9, bench_couplings C3, bench_engine_parts G5·G6 (기준해와 Simscape 모두 통과).
- 단위 시험: lib_driveline engines (풍력 터빈 일률), engine_parts (피스톤 토크 표) 기대값을 새 식으로 바꿨다.
