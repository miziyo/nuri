# 203 Driveline 차체와 타이어 (1차)

## 블록

| Simscape Driveline 블록 | Nuri | 식 |
|---|---|---|
| Vehicle Body | `VehicleBody` | m V' = q − ½ C_d ρ A (V + V_w)\|V + V_w\| − m g sin β, 앞·뒤 바퀴 하중 출력 |
| Tire-Road Interaction (Magic Formula) | `TireRoadInteractionMagicFormula` | κ = (r Ω − V)/max(\|V\|, V_th), F_x = N D sin(C atan(B κ − E (B κ − atan B κ))) |
| Tire (Magic Formula) | `TireMagicFormula` (합성 부품) | 타이어 관성 + 위 노면 상호작용 |
| Tire (Simple) | `TireSimple` | 미끄럼 없는 굴림 V = r Ω (구속) |

`VehicleBody`의 하중 출력 N_F, N_R (축당 바퀴 하나)은 h q / (a + b)만큼 앞에서 뒤로 옮겨진다 (q는 견인력의 합).
타이어의 수직 하중은 입력이다. 차체 출력을 같은 회로망의 타이어 입력에 이으면 대수 고리가 되므로, 시험 모델은 일정한 하중을 준다.

뒤로 미룬 블록 (203b, `.ssc` 확인 뒤): Three-Axle Vehicle Body, Longitudinal Vehicle, Tire (Friction Parameterized), Rolling Resistance, Road Profile.

## 식의 출처

`.ssc` 원본 대기 중. 문서의 식과 Pacejka Magic Formula 표준식을 우리 기호로 다시 썼다. 타이어 이완 길이 (relaxation) 선택지는 아직 없다.

## 시험 모델 (`benchmarks/lib_driveline/vehicle_tires_fixtures.jl`)

- V1: 차체만 30 m/s에서 맞바람과 오르막으로 감속.
- V2: 축 토크 → Magic Formula 타이어 → 차체 가속.
- V3: 축 토크 → 관성 + 단순 타이어 → 차체 가속 (관성과 차체가 강체로 묶인 종속 상태).

## 기준해

손으로 세운 상태식을 DOPRI5 (rtol 1e-12)로 기록 시각 사이마다 푼다.

## 합격 기준

DOPRI5와 BDF (rtol 1e-10)가 기준해와 상대 오차 1e-8 안. Magic Formula 해석 기울기가 중심 차분과 rtol 1e-6 안.
