# 작업 폴더 lib_driveline

범위: Simscape Driveline. 작업 번호 200–299. 규칙은 [README.md](README.md)에 있다.

## 진행

| 항목 | 값 |
|---|---|
| 전체 블록 | 164 |
| 끝난 블록 | 143 (변속기 6종의 하위 블록 85줄 포함) |
| Simscape 비교 대기 | 200 (S1~S10), 201 (P1~P4), 202 (C1~C4), 202b (R1~R4), 203 (V1~V3), 204 (E1~E4), 205 (T1~T6). 매개변수 이름표는 PC 폴더 `local/ssc/lib_driveline_block_parameters.csv`에 있다 (2026-12-18, 3,576줄). 변속기 7종 구조표는 `local/ssc/lib_driveline_transmissions/` (하위 블록 915개, 연결망 `nets.csv` 104개, 클러치 표 `masks.csv`) |
| 원본과 다른 점 (고칠 것) | `.ssc` 대조 결과 (2026-12-18). 206 1차에서 고침: Torsional Spring-Damper·Shock Absorber, Universal Joint (입력 A, 강체 대신 유연), Rope Drum (강체). 206b에서 고침: Tire (Magic Formula) peak·Pacejka·smoothSat·유연부·구름 저항, Tire (Simple) 유연성·관성, Vehicle Body 피치. 206d에서 고침: 비선형 스프링·감쇠기 다항식, Vehicle Body 출력, Tire 관성 기본값, Variable Ratio Transmission 가중, 사인 원천 포트 순서. 210에서 고침 (MATLAB 탐침): Air Spring 표 모델, Torque Converter 두 모드. 남음: 없음 |

## 인수인계 (다음 작업자가 먼저 읽는다, 2026-12-22)

사용자 상시 지시: 묶음이 끝날 때마다 이 절을 고쳐 다음 AI가 바로 다음 작업을 하게 한다. 이 절은 묶음 PR에 같이 넣는다.

### 지금 상태

- 끝난 블록 143 / 164. 마지막 병합: 209 엔진 부품 (PR #50). 210 (토크 컨버터 두 모드, 공기 스프링 표 모델)은 다음 PR.
- 남은 블록 21개:
  1. SI Combustion Cylinder, Spark Ignition Engine (2개). 공개 `.ssc`, 18모드 차트와 사건 (IVC, EVO, EVC, IVO, 150°, 점화,
     630°). PC 원격 세션이 요약을 보냈다 (아래 "PC 자료").
  2. Belt Pulley (1개). 탐침 확인: Modal 정지 한계 F_drive (1 − e^(−μs θ)), 미끄럼 (μk/μs) 배, F_drive는 큰 장력,
     한쪽 압축이면 미끄러짐. 속도식 −β V_A = V_C − R ω − β V_rel, V_B = V_C + R ω + β V_rel.
  3. Transmission (기어 블록 1개, 보호 `.sscp`). 식은 아직 받지 않았다.
  4. 9-Speed 변속기 (하위 블록 16줄). Dog Clutch two-mode 탐침 확인: S 참이고 |ω_R − ω_H| < 5 rpm이면 강체 잠김
     (각운동량 보존 속도 점프), 토크 한계 없음, S 거짓이면 바로 풀림. 9-Speed 안 A는 처음 풀림, F는 처음 잠김.
     기존 `BacklashDogClutch` (공통 `backlash_dog_clutch.jl`)와 변속기 틀 `transmissions.jl`을 본다. 연결망은 PC
     `local/ssc/lib_driveline_transmissions/nets.csv`.
- Motor & Drive 탐침 확인: 지연 1차 Tc 0.02 s 뒤 포화 (지연 상태는 포화 안 함), 손실 k τ², |I| = (τ ω + P_loss)/V.
  208 `MotorDrive`와 맞는지 대조해야 한다 (포화 순서).

### 다음 할 일 (순서)

1. 211 Belt Pulley + Motor & Drive 대조.
2. 212 9-Speed (Dog Clutch two-mode 부품부터).
3. 213 SI Combustion Cylinder, Spark Ignition Engine.
4. Transmission 식을 PC에 요청 (문서 식과 매개변수 CSV).
5. CLI 등록 (`register_network_component!`, 작업 폴더 index에서).

### PC 자료 받는 법

- `start_remote_control` (PC의 julia 작업 폴더)에 instructions로 질문하면 PC 세션이 답한다. 읽기 전용, `local/` 커밋 금지.
- 받은 요약은 클라우드 `/mnt/project-files/driveline-specs/` (엔진 부품, 탐침 결과, SI 실린더 모드 차트 `sicyl.md`)에 모았다.
  저장소에는 넣지 않는다 (MathWorks 원문 보호).
- MATLAB 탐침 스크립트는 PC `local/probes_sdl/`에 있다.

### 시험 요령

- 작업 폴더 시험: `julia --project=. test/run_changed.jl` (약 9분). 정리 규칙: `test/cleanup.jl`.
- 공통 파일을 고치면 그 패키지 전체 시험 (NuriNetwork 약 1시간 50분, 조각으로 나눠 병렬).
- 감시 함수는 양수면 모드 정리 때 `next_mode`가 불린다. 대부분 시간 양수인 감시 함수를 쓰지 않는다 (209 점화기 참고).

## 제안 작업 순서 (같은 식 블록을 묶는다)

- 200 스프링·감쇠기 10개 (선형·비선형·가변, 회전·병진)와 Torsional Spring-Damper: 같은 힘 식에 특성 함수만 다르다.
- 201 원천 8개 (사인, 잡음)와 일률 센서 2개.
- 201b 관성·하중 3개 (가변 관성, 가변 질량, 불균형 하중). Battery (System-Level)는 전기 식이라 따로 한다.
- 202 연결·구동 13개 (Torsional Spring-Damper는 200으로 옮김. 벨트, 체인, 케이블, 로프 드럼, 유연 축, 유니버설 조인트, 토크 컨버터 등).
- 203 타이어·차량 9개 (Magic Formula 공통식 먼저).
- 204 엔진·모터 13개 (Generic Engine, 프로펠러, 피스톤 엔진 부품).
- 205 기어 2개 (Limited-Slip Differential, Transmission).
- 205 변속기 6종 (85줄, 9-Speed 제외). 클러치·유성 기어·관성을 짜 맞춘 합성 부품. 9-Speed (도그 클러치)는 뒤로.
- 206 `.ssc`와 다른 기존 블록 고치기 (1차 4개 끝, 2차 타이어·차체 등). 207 Limited-Slip Differential, Transmission (기어).

작업 폴더 스레드가 식을 보고 묶음을 더 나누거나 합쳐도 된다. 바꾸면 이 목록을 고친다.

## 묶음 (라이브러리, 절, 그룹별 블록 수)

| 라이브러리 | 절 | 그룹 | 블록 |
|---|---|---|---|
| Simscape Driveline | Couplings & Drives | - | 14 |
| Simscape Driveline | Couplings & Drives | Springs & Dampers | 10 |
| Simscape Driveline | Engines & Motors | - | 8 |
| Simscape Driveline | Engines & Motors | Engine Subcomponents | 5 |
| Simscape Driveline | Gears | - | 2 |
| Simscape Driveline | Inertias & Loads | - | 3 |
| Simscape Driveline | Sensors | - | 2 |
| Simscape Driveline | Sources | - | 9 |
| Simscape Driveline | Tires & Vehicles | - | 7 |
| Simscape Driveline | Tires & Vehicles | Tire Subcomponents | 2 |
| Simscape Driveline | Transmissions | 10-Speed | 14 |
| Simscape Driveline | Transmissions | 4-Speed CR-CR | 13 |
| Simscape Driveline | Transmissions | 4-Speed Ravigneaux | 12 |
| Simscape Driveline | Transmissions | 6-Speed Lepelletier | 16 |
| Simscape Driveline | Transmissions | 7-Speed Lepelletier | 18 |
| Simscape Driveline | Transmissions | 8-Speed | 12 |
| Simscape Driveline | Transmissions | 9-Speed | 17 |

## 끝난 작업

| 작업 | 블록 수 | 병합 | Simscape 비교 |
|---|---|---|---|
| 200 스프링·감쇠기 | 11 (Rotational/Translational Damper는 Foundation 부품과 같은 식) | #11 | 대기 |
| 201 원천·일률 센서 | 10 | #11 | 대기 (사인 원천만) |
| 202 연결 (가변비 변속, 유니버설 조인트, 토크 컨버터, 유연 축) | 4 | #14 | 대기 |
| 202b 케이블, 로프 드럼, 공기 스프링, 충격 흡수기 | 4 | #15 | 대기 |
| 203 차체, Magic Formula 타이어 2종, 단순 타이어 | 4 | #16 | 대기 |
| 204 일반 엔진, 공기·선박 프로펠러, 풍력 터빈 | 4 | #17 | 대기 |
| 205 변속기 6종 (10단, 4단 CR-CR, 4단 Ravigneaux, 6단, 7단, 8단) | 85 | #23 | 대기 (CR-CR 2~4단은 206c에서 고침) |
| 206 `.ssc` 맞추기 1차 (Torsional Spring-Damper, Shock Absorber, Universal Joint, Rope Drum) | 0 (기존 4개 고침) | #24 | 대기 |
| 206b `.ssc` 맞추기 2차 (Tire 3종, Vehicle Body 피치) | 0 (기존 4개 고침) | #26 | 대기 |
| 206c 공통 풀이기: 변속 중 클러치 동시 잠김 (NuriODE 사건 위치, NuriNetwork 겹친 구속) | 0 (CR-CR 2~4단 고침) | #42 | 대기 |
| 206d `.ssc` 맞추기 3차 (다항식 스프링·감쇠기, 차체 출력, 타이어 관성, 가변비 변속) | 0 (기존 블록 고침) | #44 | 대기 |
| 207a Limited-Slip Differential | 1 | #44 | 대기 |
| 207b 하중·차량 (Variable Inertia, Variable Mass, Unbalanced Load, Rolling Resistance, Road Profile, Longitudinal Vehicle, Tire (Friction Parameterized), Three-Axle Vehicle Body) | 8 | #44 | 대기 |
| 208 Chain Drive, Belt Drive, Rod, Battery (System-Level), Motor & Drive (System Level), Crankshaft | 6 | #44 | 대기 |
| 209 엔진 부품 (Air Intake, Exhaust Manifold Thermal, Ignition Trigger, Bearing, Piston, Piston Engine) | 6 | #50 | 대기 |
| 210 탐침으로 고침 (Torque Converter 두 모드, Air Spring 표 모델) | 0 (기존 2개 고침) | #PR210 | 대기 |
