# 206b Driveline 타이어와 차체를 `.ssc`에 맞추기 (2차)

| 블록 | 예전 | 이제 (`.ssc`와 같음) |
|---|---|---|
| Tire (Magic Formula) | 일정 계수 (B, C, D, E)만, κ = (rΩ − V)/max(|V|, V_th) | 매개변수화 3개: peak (기본, F_z1 3000, F_x1 3500, κ₁ 10 %), constant, 하중 의존 Pacejka. 미끄럼은 smoothSat (V_low 1, 폭 0.1, ±1.5). 굴림 반지름 → (선택) 세로 유연부 k 1e6, c 1000 → 트레드 → 허브. 선택 관성, 선택 구름 저항 (constant), 출력 S |
| Tire-Road Interaction (Magic Formula) | 한 부품 | 굴림 반지름 + 트레드 힘 합성, 출력 S |
| Tire (Simple) | 구속만 | 선택 유연부 (회전 스프링 k r², 감쇠기 c r²), 선택 관성 |
| Vehicle Body | 피치 없음 | 선택 피치 모델 (J 4000, 앞·뒤 k 1e4, c 1e4) |

## 새 부품과 함수

- `smooth_saturation`, `tire_slip(V_T, V_H)`, `magic_curve`, `magic_formula_force(매개변수화, N, S)`.
- `MagicFormulaPeak`, `MagicFormulaPacejka` (배율 λ = 1), `MagicFormulaTread` (트레드–허브 힘, 입력 N, 출력 S),
  `WheelAxle` (예전 `TireSimple`의 구속 식).

## 원본과 남은 차이 (PC 확인 필요)

- 유연부·관성 선택지의 기본값 (켬/끔)은 `.ssc` 요약에 없다. 유연부 끔, Magic Formula 관성 켬 (J 1),
  Simple 관성 끔으로 두었다.
- 굴림 반지름은 constant만. Magic Formula 굴림 반지름 식, 구름 저항의 압력·속도, ISO, MF 매개변수화는 아직이다.
- Vehicle Body 피치의 현가 하드 스톱은 아직이다. 출력 순서 (`.ssc`는 V, NR, NF로 보임)는 (N_F, N_R)로 두었다.

## 시험

- V2: peak 매개변수화 (독립 식으로 다시 쓴 기준해), 출력에 S 추가.
- V4: constant 계수 + 세로 유연부 + 구름 저항. 기준해는 트레드 마디 힘 균형을 뉴턴으로 푼다.
- V5: V3 + 피치 모델.
