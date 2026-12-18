# 501 — 굽은 관 2개 (Pipe Bend (TL), Pipe Bend (G))

작업 501 (관)의 첫 묶음이다. 굽은 관은 굽힘 손실과 벽 마찰에 내부 체적의 질량·에너지 저장을 더한다. 규칙은 [docs/lanes/README.md](../lanes/README.md)를 따른다.

## 식의 출처

Simscape 원본 `pipe_bend.ssc` (Pipe Bend (TL) 1.5, Pipe Bend (G) 1.5)와 포트 대류 `port_convection.ssc`를 PC에서 읽었다 (2026-12-18, 원문은 커밋하지 않음).
마찰 함수 `pipe_pressure_loss`와 기체 `pipe_friction`은 암호화 파일이다. 그래서 작업 500의 `pipe_bend_half_loss`를 쓴다 (Pipe Bend (IL)에서 Simscape와 5.6e-8로 맞음).

## 블록

| Simscape 블록 | Nuri 타입 | 내부 미지수 | 상태 |
|---|---|---|---|
| Pipe Bend (TL) | `PipeBendTL` | ṁ_A, Φ_A, T_cA, ṁ_B, Φ_B, T_cB | (p, T_I) |
| Pipe Bend (G) | `PipeBendG` | ṁ_A, Φ_A, T_outA, ṁ_B, Φ_B, T_outB | (p, T_I) |

- 기하와 K는 `PipeBendIL`과 같다 (L = r θ, S = π d²/4, V = S L, K = C_θ · Crane(r/d) · f_T).
- 압축성 있음: 각 포트에서 p_X − p_I = Δp_X(L/2, K/2) (± ρ_I g Δz/2, TL만), 체적실 질량·에너지 식.
  TL 에너지 식에는 −ṁ_avg g Δz 항이 있다.
- 압축성 없음: 물성은 (T_I, (p_A + p_B)/2). ṁ_A + ṁ_B = 0, p_A − p_B = 2Δp(ṁ_A) (+ ρ_I g Δz, TL만).
  에너지 식의 압력 상태 p_c는 부피 일정 조건을 따르고 에너지 식에 ρ_nom/ρ_c를 곱한다.
- 포트 대류: TL은 열전도 컨덕턴스 G (길이 척도 L/2), 기체는 역류 Mach 문턱과 운동 에너지 항 (ṁ/(Sρ_I))²/2.
- 압축성 없는 TL은 ṁ_A가 암시 꼴 미지수라서 Newton 걸음 한도를 쓴다 (작업 500b와 같은 방법).

## 명세와 다른 점

- 압축성 없는 굽은 관의 p_c 시작값: Simscape는 (p_A + p_B)/2 (시작 식), Nuri는 `nominal_pressure_Pa`다.
  ρ_nom도 (`nominal_temperature_K`, `nominal_pressure_Pa`)에서 읽는다. 차이는 Δp/β 수준 (물 약 5e-5)이다. Simscape 비교 뒤 다시 본다.

## 범위 밖

- Pipe Bend (MA)는 습공기 체적실 (수증기·미량 기체)을 쓰고 원문이 암호화되어 있다. 다음 묶음 501b에서 문서 식으로 한다.
- CLI 등록은 공통 `register_network_component!` PR이 병합된 뒤 한다.

## 벤치마크 (`benchmarks/lib_fluid_systems/bench_pipe_bends.jl`)

- B1 (TL, 물): 사인 압력 입구 (330 K, 2~4 bar) → 유량 센서 → 굽은 관 1 (d 10 mm, r 0.5 m, 180°, Δz 0.3 m)
  → 굽은 관 2 (d 8 mm, r 0.3 m, 90°, Δz −0.2 m) → 유량 센서 → 출구 (1.5 bar, 300 K). 둘 다 압축성 없음.
- B2 (기체, 공기): 사인 압력 입구 (330 K, 1.2~1.5 bar) → 굽은 관 1 (압축성 있음, r 0.5 m, 180°)
  → 굽은 관 2 (압축성 없음, r 0.2 m, 90°) → 출구 (1.1 bar, 300 K). 지름은 모두 10 mm, 포트 면적이 같다.
- 출력: 입구 ṁ, Φ, 출구 ṁ, 가운데 절점 p, T.
- 독립 기준해 (`pipe_bends_fixtures.jl`): 원본 식을 따로 쓴 코드. 대수 미지수는 이분법, 상태는 NuriODE DOPRI5 (rtol 1e-12).
- 압축성 있는 TL은 물 β 때문에 체적실 시간 상수가 매우 짧아 벤치마크에서 빼고 단위 시험에서 본다.
- Simscape 비교: `benchmarks/matlab/simscape_lib_fluid_systems_pipe_bends.m` (PC 큐). CSV가 없으면 건너뛴다.

## 단위 시험 (`packages/NuriNetwork/test/lib_fluid_systems/pipe_bends.jl`)

1. 매개변수 검사와 시작 상태. 2. 부품 야코비안과 중심 차분 (TL, G × 압축성 두 방식 × 정방향, 역방향, 작은 유량).
3. 정상 상태에서 압축성 두 방식이 같은 유량과 온도를 낸다 (rtol 1e-9). 4. B1, B2와 독립 기준해 (BDF rtol 1e-10, 오차 < 2e-8).
