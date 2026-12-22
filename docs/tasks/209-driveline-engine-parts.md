# 209 Air Intake, Exhaust Manifold Thermal, Ignition Trigger, Bearing, Piston, Piston Engine

공개 `.ssc`와 보호 `.sscp`의 문서 식 (PC 원본, 저장소에 올리지 않음)을 따른다. 새 파일 `lib_driveline/engine_parts.jl`.

- Air Intake `AirIntake`: 포트 없음, 입력 (Thr, ω), 출력 P_im. 스로틀 각 1차 지연 (원본 선언대로 0에서 시작),
  원본 3차 면적 맞춤식 (박힌 3° 항 포함), 층류·아음속·초크 유량, 실린더 흡입 ω V_d P_im / (2 R T) (ω는 rad/s 그대로).
- Exhaust Manifold Thermal `ExhaustManifoldThermal`: 열 흐름 1차 지연 k_gas, 대류와 복사 손실.
- Ignition Trigger `IgnitionTrigger`: 1~4기통, spa = 360 − SA 상승 교차에서 점화, 짝 실린더 끄기 표, 1기통 540° 끄기,
  Sw 끄기. 원본 판정 창 (spa, spa + 0.1°)을 지남 비트로 다시 쓴다.
- Bearing `Bearing`: 구름 (상수 또는 rpm 표 μ), 저널 (Hersey 수 정규화 표), 고정 또는 입력 하중. tanh(4ω/ω_th) 매끄럽게 하기.
- Piston `Piston`, Piston Engine `PistonEngine`: 각도 압력 표 × 스로틀, 크랭크·커넥팅 로드 팔, 점성 마찰. 4기통 오프셋
  (0, 180, 360, −180)°.

## 미룸

- 연료 모델 (Piston FC 포트), Piston Engine 축 동역학, Bearing 케이스 포트 출력 F와 고장 감쇠, SI Combustion Cylinder와
  Spark Ignition Engine (210).

## 시험

- 단위 `test/lib_driveline/engine_parts.jl`, 벤치 G1~G7 (`bench_engine_parts.jl`).
