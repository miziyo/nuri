# 050 유성 기어 조사 기록

대상: Simscape Driveline 유성 기어 부품 3개 (Sun-Planet, Ring-Planet, Planet-Planet)와 조합 기어 (Planetary Gear, Compound Planetary Gear, Double-Pinion Planetary Gear, Ravigneaux Gear). Sun-Planet Bevel, Sun-Planet Worm Gear는 051로 미룬다 (웜은 동력 방향별 효율과 자기 잠김이 있어 다른 법칙이다).

## 1. 소스

- 읽을 수 있음: `+sdl/+gears/+planetary_subcomponents/planet_planet.ssc`, `planetary_gear.ssc`, `compound_planetary_gear.ssc`, `ravigneaux_gear.ssc`.
- 암호화: `sun_planet.sscp`, `ring_planet.sscp`, `double_pinion_planetary_gear.sscp`, `rot_damper_th.sscp`. 검은 상자 시험으로 정했다 (`loss_probe.m`, `fit_loss.py`).

## 2. 법칙 (Simscape 시험으로 확인)

공통 손실 토크 (planet_planet.ssc 원문, η는 효율, p_th는 동력 문턱):

    Trq(t, w) = t/(2η) ((1 − η²) tanh(4 t w / p_th) + 2η − η² − 1)

모드 전환이 없는 매끄러운 식이다. t가 Trq 식 안에 있어 내부 미지수의 비선형 대수식이 된다.

| 부품 | 비 | 운동학 | 토크 (유입 토크) | 손실 쪽 | 점성 |
|---|---|---|---|---|---|
| Planet-Planet | r = N_Po/N_Pi | ω_Po = −ω_Pi/r + (1 + r)/r ω_C | t_Pi = t_Po/r + Trq(t_Pi, ω_Pi − ω_C), t_C = −(1 + r)/r t_Po − Trq | Pi–C | μ (ω_Pi − ω_C), Pi–C |
| Sun-Planet | g = N_P/N_S | ω_S = −g ω_P + (1 + g) ω_C | t_S = t_P/g + Trq(t_S, ω_S − ω_C), t_C = −t_S − t_P | S–C | μ (ω_S − ω_C), S–C |
| Ring-Planet | g = N_R/N_P (> 1) | g ω_R = ω_P + (g − 1) ω_C | t_P = −t_R/g + Trq(t_P, ω_P − ω_C), t_C = −t_R − t_P | P–C | μ (ω_P − ω_C), P–C |

- 세 부품 모두 t_A + t_B + t_C = 0 (회전 평형)이다. t는 마디에서 부품으로 흘러드는 토크다 (Simscape branch `t : X.t -> *`).
- 고침 (2026-12-08): 첫 기록의 Sun-Planet 식 t_S = −t_P/g는 틀렸다 (시험 스크립트의 센서 부호를 그대로 옮김). 동력 보존 (마찰 없음, ω_C = 0에서 t_S ω_S + t_P ω_P = 0)과 아래 시험 모델 8개의 Simscape 비교 (3e-10)가 t_S = +t_P/g를 확인한다.
- 확인 잔차 (ode15s RelTol 1e-10, 2 s, 사인 속도로 두 동력 방향과 문턱 구간을 지남): PP1 2.1e-11 (소스 식 그대로), SP1 2.1e-11, SP2 1.4e-13, RP1 4.7e-13, RP2 3.6e-12 N·m.
- 온도 의존 효율 (`friction_model` 3): η(T)는 온도표의 선형 보간 (밖은 끝값). 열 질량 m dT/dt = Trq · ω_rel + μ ω_rel² + Q_H. 점성 열도 열 질량으로 간다. TD0 토크 잔차 6.4e-11, TD1 5.6e-10, 온도 잔차 1.1e-5 K (사다리꼴 적분 오차).
- 포트 배치 (Simulink 블록): Sun-Planet LConn C (, H), RConn P, S. Ring-Planet LConn C, P (, H), RConn R. Planet-Planet LConn C (, H), RConn Po, Pi.
- 운동 센서의 PS 출력은 RConn(2)가 각속도, RConn(3)이 각도다 (첫 실행에서 각도를 기록해 손실 식이 맞지 않았다).

## 3. 조합 기어 (소스에서 읽음)

- Planetary Gear: Sun-Planet (g = (NR/NS − 1)/2)와 Ring-Planet (g = 2 NR/NS / (NR/NS − 1))을 C, P로 잇는다. 효율 [η_SP, η_RP], 문턱 [S–C, P–C], 점성 [μ_S, μ_P]. 선택 관성 (sun, ring, carrier + m_P r_C², planet).
- Compound Planetary Gear: ring_planet (NR/NP), sun_planet (NP/NS), 같은 C, P.
- Ravigneaux Gear: sun_planet 둘 (큰 해, 작은 해), ring_planet, planet_planet. 비는 소스 식.
- Double-Pinion: 암호화. Ring-Planet, Planet-Planet, Sun-Planet 조합 (문서). 비 식은 시험으로 정한다.

## 4. Double-Pinion Planetary Gear (시험으로 정함, `dp_probe.m`, `dp_inertia.m`)

- 포트: LConn C, S (, H), RConn R. 기어비 3에서 운동학 (ω_S − ω_C) = rs (ω_R − ω_C) 잔차 1.3e-15 (기어비 2에서는 C와 S가 대칭이라 구분되지 않음).
- 분해: Sun-Planet (g = (rs − 1)/(2 (1 + popi)), 노드 C, Pi, S), Planet-Planet (r = popi, C, Po, Pi), Ring-Planet (g = rs/(popi g_sp), C, Po, R).
  효율, 문턱, 점성의 순서는 [Sun-Planet, Ring-Planet, Planet-Planet]. 블록과 부품 조립의 토크 차이 1.5e-14 (효율), 1.8e-13 (점성). 다른 순서는 0.56 N·m 이상 차이.
- 관성 옵션: 해 J_S, 링 J_R, 운반대 J_C + m_Pi (r_S + r_Pi)² + m_Po (r_S + 2 r_Pi + r_Po)², 안쪽 유성 J_Pi, 바깥 유성 J_Po. 세 포트 토크 구동의 각속도 차이 1.8e-15. 후보 r_R − r_Po = rs r_S − r_Po는 0.2 차이.
- 시험 방법 주의: 속도 원천으로 구동한 포트에 관성이 붙으면 입력 미분이 필요해서 Simscape가 멈춘다 (30분). 관성 시험은 세 포트 모두 토크로 구동한다.

## 5. 시험 모델과 기준해 (2026-12-08)

- 모델 8개 (`models.jl`, `benchmarks/matlab/simscape_planetary.m`): PG1 (Planetary 마찰 없음 + 관성), PG2 (일정 효율, 문턱 기본값 0.001 W), PG3 (온도 의존), CP1 (Compound + 관성), DP1 (Double-Pinion + 관성), RV1 (Ravigneaux + 관성), RV2 (Ravigneaux 온도 의존), ST1 (부품 셋 조립, 온도 의존, 열 포트 공유, 유성 관성 블록). 4 s, 기록 201개, 처음 속도 0.
- 독립 기준해 (`reference.jl`): 모든 마디의 ω와 T를 상태로 두는 줄인 ODE. 우변마다 가속도와 맞물림 토크를 Newton으로 구한다. NuriODE DOPRI5 rtol 1e-13, 기록 간격마다 다시 시작, 온도가 효율표의 점을 지나는 시각을 이분법으로 찾아 다시 시작.
- 기준해 자체 오차 (rtol 1e-12 해와의 상대 차이): PG1 6.4e-14, PG2 6.8e-12, PG3 1.4e-12, CP1 3.2e-13, DP1 8.9e-14, RV1 1.5e-13, RV2 2.0e-13, ST1 2.5e-13.
- Simscape (ode15s RelTol 1e-10) 대 기준해: PG1 3.5e-10, PG2 4.1e-10, PG3 3.1e-10, CP1 3.0e-10, DP1 4.1e-10, RV1 4.9e-10, RV2 3.6e-10, ST1 5.9e-10.
- 부품 블록의 처음 온도는 `temperature_specify = on`, `temperature_priority = High`가 있어야 적용된다 (없으면 300 K로 시작해 ST1이 7e-3 차이).
- 파일: `benchmarks/data/planetary_reference_<이름>.csv`, `benchmarks/data/simscape_planetary_<이름>.csv`.

## 6. 남은 일

- Nuri 시제품 (부품 셋 + 조합 넷 + 열 포트)으로 오차 한계와 속도를 잰다.
- 명세를 쓴다.
