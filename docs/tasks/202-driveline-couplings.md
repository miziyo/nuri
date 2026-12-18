# 202 Driveline 연결 블록 (1차)

비가 바뀌는 연결 2개, 토크 컨버터, 유연 축을 묶었다. 벨트·체인·케이블 등은 202b로 넘긴다.

## 블록

| Simscape Driveline 블록 | Nuri | 식 |
|---|---|---|
| Variable Ratio Transmission | `VariableRatioTransmission` | r = ω_B/ω_F (입력), dδ/dt = ω_B − r ω_F, τ = k δ + c (ω_B − r ω_F), q_B = τ, q_F = −r τ |
| Universal Joint | `UniversalJoint` | r = (1 − sin²β cos²θ_B)/cos β, 나머지는 위와 같은 유연 연결 |
| Torque Converter | `TorqueConverter` | τ_I = ω_I\|ω_I\|/K(SR)², τ_T = −TR(SR) τ_I, SR = ω_T/ω_I |
| Flexible Shaft | `FlexibleShaft` (합성 부품) | 요소 N개: 관성 J/N (끝은 J/2N), 요소 강성 N k, 감쇠 N c |

비가 바뀌는 이상 구속은 종속 상태의 입력 미분을 요구한다 (회로망이 지원하지 않는다). 그래서 Simscape의 유연성 선택지와 같은
꼴로 연결부 강성과 감쇠를 둔다. 기본값 k = 1e5 N·m/rad, c = 100 N·m·s/rad.

토크 컨버터는 |ω_I| < ω_th에서 SR = ω_T ω_I/ω_th²로 0 나눗셈을 피한다. 지연 (시간 상수) 선택지는 아직 없다.

## 식의 출처

`.ssc` 원본 대기 중. 문서의 블록 설명과 표준 식 (카르단 조인트 속도비, 토크 컨버터 K-계수)을 우리 기호로 다시 썼다.

## 시험 모델 (`benchmarks/lib_driveline/couplings_fixtures.jl`)

- C1: 토크 → J_B — 가변비 변속 (r = 2 + 0.5 sin t) — J_F + 감쇠.
- C2: 각속도 10 rad/s — 유니버설 조인트 (β = 0.4 rad) — J_F + 감쇠.
- C3: 임펠러 100 rad/s — 토크 컨버터 — 터빈 관성 + 부하 감쇠. 임펠러 토크도 출력.
- C4: 토크 → 유연 축 (N = 3) — 끝 관성.

## 기준해

손으로 세운 상태식을 DOPRI5 (rtol 1e-12)로 기록 시각 사이마다 푼다.

## 합격 기준

- DOPRI5와 BDF (rtol 1e-10)가 기준해와 상대 오차 3e-7 안.
- 토크 컨버터 해석 편미분이 중심 차분과 rtol 1e-6 안.
- 유니버설 조인트의 한 바퀴 평균 속도비가 1 (1e-10 안).
