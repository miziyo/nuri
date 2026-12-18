# 206 Driveline 기존 블록을 `.ssc`에 맞추기 (1차)

PC의 `.ssc` 원본 (local/ssc, 저장소에 넣지 않음)과 기존 블록을 대조한 결과, 구조가 다른 블록을 고친다.
이번 1차는 4개 블록이다. 나머지 (Tire, Vehicle Body, 비선형 스프링, Air Spring, Torque Converter 등)는 2차로 한다.

| 블록 | 예전 | 이제 (`.ssc`와 같음) |
|---|---|---|
| Torsional Spring-Damper | 스프링 + 감쇠기 + 백래시 | 스프링 + (쿨롱 마찰 또는 감쇠기) + 선택 하드 스톱 (`SpringFrictionStop`) |
| Shock Absorber | 스프링 + 감쇠기 + 행정 끝 멈춤 (항상) | 같은 합성 (병진). 하드 스톱은 선택, 기본 끔 |
| Universal Joint | 굽힘각 매개변수, r = ω_B/ω_F | 입력 A (굽힘각, ±A_max로 자름), r = ω_F/ω_B = cos A / (1 − sin²A cos²θ_B), 유연부는 F 쪽 (k 1e6, b 1e3) |
| Rope Drum | 늘어나는 로프 (케이블 식, 느슨 모드) | 강체: v_A = r ω, v_B = −s v_A, τ_S = b ω − r (f_A − s f_B), 감김 방향, 선택 드럼 관성 |

## 원본과 남은 차이

- Universal Joint의 `.ssc` 기본값은 강체 연결이다. 이 구속은 θ_B에 비선형이라 회로망 풀이기
  (`dependent_states.jl`)가 다루지 못한다. 그래서 `.ssc`의 유연성 선택지를 항상 쓴다.
- Torsional Spring-Damper의 마찰 점성 b는 쿨롱 마찰을 켤 때 `ConstantFriction`의 점성 항으로 들어간다.

## 새 부품

- `ConstantFriction{D}`: 한계가 일정한 마찰 (`FrictionClutch` 핵심 재사용). tK = T_c, 정지 한계 ±r T_c.
- `SpringFrictionStop{D}`: 스프링, 마찰 또는 감쇠기, 하드 스톱을 병렬로 묶은 합성 부품.
- `RopeDrumConstraint`: 로프 드럼의 강체 구속 (내부 미지수 f_A, f_B).

## 시험

- S9: 스프링 + 감쇠기, 감쇠 진동 닫힌 해. S10: 스프링 + 쿨롱 마찰 (T_c 0.3, r 1.1), 반주기마다 조화 운동을 잇고 고착 확인.
- R2: 강체 로프 드럼 + 드럼 관성 + 양 끝 질량 + 스프링 (자유도 1, 손으로 세운 식).
- R4: 충격 흡수기 + 하드 스톱 (:full_damped), 예전 기준해 그대로.
- C2: 유니버설 조인트, 입력 A = 0.4 rad, 새 속도비와 F 쪽 유연부로 다시 세운 기준해.
