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
| Sun-Planet | g = N_P/N_S | ω_S = −g ω_P + (1 + g) ω_C | t_S = −t_P/g + Trq(t_S, ω_S − ω_C), t_C = −t_S − t_P | S–C | μ (ω_S − ω_C), S–C |
| Ring-Planet | g = N_R/N_P (> 1) | g ω_R = ω_P + (g − 1) ω_C | t_P = −t_R/g + Trq(t_P, ω_P − ω_C), t_C = −t_R − t_P | P–C | μ (ω_P − ω_C), P–C |

- 세 부품 모두 t_A + t_B + t_C = 0 (회전 평형)이다.
- 확인 잔차 (ode15s RelTol 1e-10, 2 s, 사인 속도로 두 동력 방향과 문턱 구간을 지남): PP1 2.1e-11 (소스 식 그대로), SP1 2.1e-11, SP2 1.4e-13, RP1 4.7e-13, RP2 3.6e-12 N·m.
- 온도 의존 효율 (`friction_model` 3): η(T)는 온도표의 선형 보간 (밖은 끝값). 열 질량 m dT/dt = Trq · ω_rel + μ ω_rel² + Q_H. 점성 열도 열 질량으로 간다. TD0 토크 잔차 6.4e-11, TD1 5.6e-10, 온도 잔차 1.1e-5 K (사다리꼴 적분 오차).
- 포트 배치 (Simulink 블록): Sun-Planet LConn C (, H), RConn P, S. Ring-Planet LConn C, P (, H), RConn R. Planet-Planet LConn C (, H), RConn Po, Pi.
- 운동 센서의 PS 출력은 RConn(2)가 각속도, RConn(3)이 각도다 (첫 실행에서 각도를 기록해 손실 식이 맞지 않았다).

## 3. 조합 기어 (소스에서 읽음)

- Planetary Gear: Sun-Planet (g = (NR/NS − 1)/2)와 Ring-Planet (g = 2 NR/NS / (NR/NS − 1))을 C, P로 잇는다. 효율 [η_SP, η_RP], 문턱 [S–C, P–C], 점성 [μ_S, μ_P]. 선택 관성 (sun, ring, carrier + m_P r_C², planet).
- Compound Planetary Gear: ring_planet (NR/NP), sun_planet (NP/NS), 같은 C, P.
- Ravigneaux Gear: sun_planet 둘 (큰 해, 작은 해), ring_planet, planet_planet. 비는 소스 식.
- Double-Pinion: 암호화. Ring-Planet, Planet-Planet, Sun-Planet 조합 (문서). 비 식은 시험으로 정한다.

## 4. 남은 일

- Planetary Gear의 내부 정의 (소스에서 걸러 낸 `gear = ...` 줄)와 Double-Pinion의 비 식을 확인한다.
- 시험 모델과 기준해 (자체 기준해 + 같은 블록의 Simscape 모델).
