# 058c — 등온 액체 기계 변환기 3개

Codex 사용량 한도 (2026-12-19까지) 동안 사용자 결정 ("그냥 너가 직접해 이 동안", 2026-12-14)에 따라 검수 에이전트가 직접 구현한다. 명세는 결정 기록과 합격 기준으로 남긴다.

유체 묶음 7의 세 번째 작업이다 (사용자 승인 2026-12-14, "예, 시작"). 058a의 분야 `IsothermalLiquid`와 물성 `IsothermalLiquidFluid`를 쓴다.

참고:
- `benchmarks/matlab/il_converters_models.m` (시험 모델), `il_converters_reference.m` (독립 기준해), `simscape_il_converters.m` (Simscape 모델).

## 목표

| Simscape 블록 | Nuri 부품 | CLI `type` | 포트 |
|---|---|---|---|
| Translational Mechanical Converter (IL) | `TranslationalMechanicalConverterIL` | `translational_mechanical_converter_il` | (A, R, C) |
| Rotational Mechanical Converter (IL) | `RotationalMechanicalConverterIL` | `rotational_mechanical_converter_il` | (A, R, C) |
| Translational Mechanical Converter (IL-PB) | `TranslationalMechanicalConverterILPB` | `translational_mechanical_converter_il_pb` | (B, F, Af) |

CLI 키는 Simscape 매개변수 이름과 같다: `interface_area` (병진), `volume_displacement` (회전), `dead_volume`, `mech_orientation`, `displacement_spec` (병진) 또는 `rotation_spec` (회전), `x0` (병진) 또는 `theta0` (회전), `pressure_spec`, `environment_pressure`, `dynamic_compressibility`, `p0`, `p_nominal`. IL-PB는 `interface_area`, `dead_volume`, `pressure_spec`, `environment_pressure`, `dynamic_compressibility`, `p_init`, `p_nominal`이다.

## 식 (Simscape R2026a 소스에서 확인, Nuri 기호로 다시 씀)

공통: 액체 포트로 들어가는 질량 유량 ṁ, 액체 압력 p_I, 체적 V = V_dead + G d, 접면 변위 d. G는 변위당 체적 [m³/m 또는 m³/rad]이다.
- 압축성 있음 (기본): 상태 p_I (시작값 p0, 높은 우선순위), (dρ/dp)(p_I) V dp_I/dt + ρ(p_I) G dd/dt = ṁ, 포트 압력 = p_I.
- 압축성 없음: ρ(p_nom) G dd/dt = ṁ, p_I = 포트 압력. 상태 없음.
- 환경 압력 p_env: `atmospheric`이면 물성의 p_atm, `specified`이면 지정값 (≥ 0).

### Translational / Rotational Mechanical Converter (IL)

- G = s S (병진, S [m²]) 또는 s D (회전, D [m³/rad]). 방향 s는 `positive` +1, `negative` −1이다.
- dd/dt = v_R − v_C (또는 ω_R − ω_C).
- R에서 C로 흐르는 힘 (토크): f = G (p_env − p_I).
- 변위: `calculate`이면 d는 상태 (시작값 x0 또는 theta0, 높은 우선순위), `input_signal`이면 d는 입력 신호다.
- 검사: S 또는 D > 0, V_dead > 0, 상태 변위이면 s d(0) ≥ 0, 지정 환경 압력 ≥ 0, 시작·공칭 압력 > 0 (망에서 ≥ p_min).

### Translational Mechanical Converter (IL-PB)

- 길이 L = x_F − x_B. G = −S로 두고 d = x_B − x_F를 쓰면 V = V_dead + S L이 된다. d의 시작값은 포트 시작 변위에서 정한다 (s_B − s_F).
- dd/dt = v_B − v_F.
- B에서 F로 흐르는 힘: f = S (p_I − p_env). G = −S이므로 위 공통식 f = G (p_env − p_I)와 같다.
- 검사는 위와 같다 (변위 시작값의 부호 검사 없음).

## 범위 밖

- Simscape의 실행 중 검사 V > 1e-4 V_dead와 p ≥ p_min (ROADMAP 옵션 목록 ⑫에 더함). Nuri는 p_min에서 물성을 계산하고 멈추지 않는다.
- IL-PB 길이의 우선순위 풀이 (옵션 ⑦과 같은 이유). Nuri는 포트 시작 변위를 쓴다.

## 시험 모델 (`il_converters_models.m`, fixture `benchmarks/il_converters_fixtures.jl`)

| 모델 | 구성 | 입력 | 출력 |
|---|---|---|---|
| C1 | 기본 물성. 대기 저장조 → 압력 원천 → 유량 센서 → 고정 조임 2e-6 m² → 병진 변환기 (S 1e-3, V_dead 2e-5, x0 0.01, 압축성) → 질량 1 kg, 스프링 2e4 N/m, 감쇠기 20 N·s/m | 3e5 + 2.5e5 sin(4πt) Pa | ṁ, p₃, v, x |
| C2 | 058a I2 물성. 저장조 2e5 Pa → 압력 원천 → 층류 누설 → 회전 변환기 a (D 2e-5, V_dead 5e-5, 음 방향, 입력 각도, 지정 환경 1.5e5 Pa, p0 2e5). 같은 축에 회전 변환기 b (D 1e-5, 압축성 없음, θ0 0.3, p_nom 2e5) → 체적실 1e-4 m³ → 층류 누설 → 저장조. 관성 1e-3, 감쇠 0.02 | 1e5 + 2e5 sin(2πt) Pa, 각도 −0.6 + 0.3 sin(πt) rad | p₂, p₃, ω, φ |
| C3 | 기본 물성. 대기 저장조 → 압력 원천 → 고정 조임 1e-6 m² → IL-PB a (S 5e-4, V_dead 1e-5, B 세계, F 질량). 질량 (PB) 0.5 kg, 스프링 (PB) 1e4 N/m (자연 길이 0.05, 시작 길이 0.02), 감쇠기 (PB) 10. IL-PB b (S 2e-4, 압축성 없음, 지정 환경 3e5 Pa, p_nom 3e5, B 질량, F 세계) → 체적실 5e-5 m³ → 층류 누설 → 저장조 | 2e5 + 1.5e5 sin(6πt) Pa | p₂, p₃, v, x |

- 모든 모델의 t_end는 1 s, 기록은 201점이다.
- C1의 변환기 압력은 8.7e4 ~ 3.9e5 Pa다. C3의 체적실 압력은 3e5 ~ 2.0e6 Pa로, 압축성 없는 변환기가 액체를 밀어 넣는다.
- 기준해: 운동 방정식과 압력식을 직접 쓴 ODE (C1 상태 3개, C2·C3 상태 4개). ode89, RelTol 1e-13.
- 기준해와 Simscape의 차이 (열마다 상대): C1 ≤ 2.9e-8, C2 ≤ 1.0e-7, C3 ≤ 3.3e-8. 가장 큰 차이는 모두 속도 열이다. Simscape를 RelTol 1e-11, AbsTol 1e-14로 다시 풀면 이 차이가 4.4e-9, 1.6e-8, 5.0e-9로 줄어든다. 그래서 차이는 Simscape의 적분 오차다. Simscape 블록 순서를 거꾸로 해도 차이 0, 경고 없음.

## 단위 테스트 (`packages/NuriNetwork/test/il_converters.jl`)

1. 검사 오류 (매개변수 15개, 입력 각도의 부호 허용, 시작·공칭 압력 < p_min).
2. 닫힌 식: 일정 속도에서 병진 변환기의 힘 S s (p − p_env)와 유량 (두 방향, 압축성 있음·없음), 회전 변환기의 토크와 유량, IL-PB의 힘과 유량.
3. 닫힌 체적의 질량 보존: 압력 센서만 단 변환기를 일정 속도로 밀 때 ρ(p) V = ρ(p₀) V₀ (기본 물성, 공기 용해 물성). 한계 2e-10.
4. 기준해: 3개 모델 × 3방법의 rtol 1e-10 오차 ≤ B1 한계.
5. CLI: 예제 `examples/system/il_converters.toml` (C3), C1 사례 글, C2 사례 글 (회전, 음 방향, 입력 각도, 지정 환경 압력, 물성 블록)이 API와 `==`. 접면 면적 0과 잘못된 `displacement_spec`는 오류.

## 벤치마크 (`benchmarks/bench_il_converters.jl`)

줄 `IL_CONVERTERS <모델> <방법> rtol=<값> reference=<상대 오차> simscape=<상대 차이>`. 한계는 측정값의 4배를 유효 숫자 1개로 올린 값이다.

B1 (칸마다 rtol 1e-6, 1e-8, 1e-10):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| C1 | 6e-5, 6e-7, 6e-9 | 3e-4, 6e-6, 2e-7 | 3e-4, 6e-6, 2e-7 |
| C2 | 2e-4, 2e-6, 2e-8 | 6e-4, 2e-5, 4e-7 | 6e-4, 2e-5, 4e-7 |
| C3 | 4e-5, 3e-7, 2e-9 | 7e-5, 3e-6, 3e-8 | 5e-5, 3e-6, 3e-8 |

B2 (rtol 1e-10, Simscape): C1 2e-7, C2 4e-7, C3 2e-7. Simscape 기록의 속도 열이 기준해와 1.0e-7까지 달라서, 한계는 Nuri와 Simscape의 차이로 정했다.
