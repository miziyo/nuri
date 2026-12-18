# 501b — 습공기 굽은 관 (Pipe Bend (MA))

작업 501의 둘째 묶음이다. 규칙은 [docs/lanes/README.md](../lanes/README.md)를 따른다.

## 식의 출처

원본 `.ssc`는 암호화 파일이다. MathWorks 문서 식과 같은 판의 Pipe Bend (G) 원본 (작업 501)을 따른다.
마찰과 굽힘 손실은 `pipe_bend_half_loss`, 체적은 Constant Volume Chamber (MA)와 같은 식 (`moist_air_volume_rates`)이다.

## 블록

| Simscape 블록 | Nuri 타입 | 내부 미지수 | 상태 |
|---|---|---|---|
| Pipe Bend (MA) | `PipeBendMA` | ṁ_A, Φ_A, ṁ_w,A, ṁ_B, Φ_B, ṁ_w,B | (p, T_I, x_w,I) |

- 체적은 늘 압축성이다 (문서에 압축성 선택이 없다). 높이 차와 벽 열전달은 없다.
- 운동량: p_X − p_I = Δp_X (ρ_I = p_I/(R_I T_I), μ_I는 몰분율 혼합).
- 포트 대류: `moist_air_port_convection`, ht_I,X = h_I + (R_I T_I/p_I)²(ṁ_X/S)²/2, 길이 척도 min(L/2, 3√(4S/π)).
- 응결: 체적 응결 (`moist_air_condensation_rate`, RH_ws, τ_cond)을 체적에서 뺀다.

## 명세와 다른 점

| 항목 | Simscape | Nuri |
|---|---|---|
| 미량 기체 | 있음 | 없음 (Nuri 습공기 영역에 없다) |
| 물방울 | 응결수의 λ_d (기본 1)를 물방울로 저장하고 포트로 나른다. 증발 시간 상수 | 응결수를 모두 뺀다 (λ_d = 0) |
| 포트 대류 길이 척도 | 원본 확인 불가 | min(L/2, 3√(4S/π)), Pipe Bend (TL)의 L/2와 Pipe (MA)의 3D 한도를 합친 추정 |

응결이 없으면 앞의 두 차이는 결과에 영향이 없다. 길이 척도는 작은 유량의 열전도·확산에만 영향이 있다.

## 벤치마크 (`benchmarks/lib_fluid_systems/bench_pipe_bends.jl`, B3)

- B3: 사인 압력 입구 (330 K, 비습도 0.01, 1.2~1.5 bar) → 유량 센서 → 굽은 관 1 (r 0.5 m, 180°, 시작 1.2 bar, 300 K, 0.005)
  → 굽은 관 2 (r 0.2 m, 90°, 시작 1.15 bar, 310 K, 0.008) → 유량 센서 → 출구 (1.1 bar, 300 K, 0.01). 지름 10 mm. 응결 없음.
- 독립 기준해 (`pipe_bends_fixtures.jl`): 절점마다 수증기 식 (x_n에 선형)과 에너지 식 (T_n 이분법)을 풀고, 체적 식을 따로 써서 DOPRI5 (rtol 1e-12)로 적분한다.
- Simscape 비교: `simscape_lib_fluid_systems_pipe_bends.m`의 B3 (PC 큐). 시작 습도 매개변수 이름은 추정이다.
