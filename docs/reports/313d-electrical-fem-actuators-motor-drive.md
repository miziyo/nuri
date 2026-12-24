# 313d 보고서

Simscape Electrical FEM-Parameterized Linear Actuator, FEM-Parameterized Rotary Actuator, Motor & Drive (System Level).
식 출처는 PC 측정 `docs/problems/313c-pc-probe.md` (1, 2, 6, 8, 9절)와 기록 `benchmarks/data/simscape_lib_electrical_313c_fa_*.csv`,
`..._md_*.csv`다.

## 구현한 것

### FEM-Parameterized Linear·Rotary Actuator

- `packages/NuriNetwork/src/lib_electrical/fem_actuators.jl`: `FEMActuatorSurface` (2차원 표 보간), 공통 코어 `EEFEMActuator`,
  생성자 `FEMLinearActuator`, `FEMRotaryActuator`.
  - 포트 (+, −, R, C). 상태: 권선 전류 i, 위치 x (R − C), 속도. 내부 미지수: R 절점이 이동자에 주는 힘.
  - 미분 표 방식 v = R i + Φ_i(i, x) di/dt + Φ_x(i, x) u, 자속 표 방식은 보간한 Φ(i, x)를 이중수로 바로 미분한다.
  - 힘: 힘 표, 또는 격자점에서 Φ_x를 전류로 사다리꼴 적분한 표 (`force_model=:calculated`). 자속 표 방식의 Φ_x 격자값은
    안쪽 점에서 양쪽 기울기의 단순 평균이다.
  - 전류 벡터가 0에서 시작하면 표를 음의 전류로 펼친다 (힘, Φ_i 짝; Φ_x, Φ 홀).
  - 보간 `:linear`, `:smooth` (쌍삼차 Hermite, makima 기울기, 혼합 기울기는 네 칸의 혼합 차분을 두 방향 makima 가중치로 평균),
    표 밖 `:linear`, `:nearest`. 회전형은 주기 축이 기본이다 (P = θ_n − θ₁, 기울기와 혼합 차분도 주기로 잇는다).
  - 직선형 끝 멈춤 (모드 사건 x − x_min, x − x_max), 자화 저항 R_m (두 단자에 병렬).
- `case_registry_313d.jl`: `fem_linear_actuator`, `fem_rotary_actuator` 등록.
- `benchmarks/lib_electrical/fem_actuator_fixtures.jl`, `bench_fem_actuator.jl`: 기록 8사례 비교.
- `packages/NuriNetwork/test/lib_electrical/fem_actuators.jl`: 매개변수, 표 읽기, 자속 미분 (이중수 vs 차분), 야코비안 (차분),
  기록 4사례, 케이스 파일 키.
- `docs/simscape-inventory.csv`: 두 블록 행의 benchmark 칸.

### Motor & Drive (System Level)

- `packages/NuriNetwork/src/lib_electrical/motor_drive_system_level.jl`: `MotorDriveSystemLevel`.
  - 포트 (+, −, R, C), 입력 (토크 지령, 공급 스위치 (`enable_switch=true`)), 출력 속도 (계측이면 지연 지령, 한계, 전기 토크,
    소산 전력을 더함). 상태 T_f, ω. 내부 미지수: 회전자 토크, + 단자 전류 i (잔차 i − (T ω + P_loss)/v, 이중수 야코비안).
  - 1차 지연 뒤 한계로 자르기. 한계: 속도 표, 토크·전력, (속도, 전압) 표. 손실: 효율 한 점, 손실 표, 효율 표.
  - 간헐 과토크 상태 기계 (모드 기록, 감시 함수 하나). 직렬 저항 R_s (v = v₊ − v₋ − R_s i).
  - 이름은 Driveline의 `MotorDrive`와 겹치지 않게 `MotorDriveSystemLevel`로 했다.
- `case_registry_313d.jl`: `motor_drive_system_level` 등록.
- `benchmarks/lib_electrical/motor_drive_fixtures.jl`, `bench_motor_drive_system_level.jl`: 기록 10사례 비교.
- `packages/NuriNetwork/test/lib_electrical/motor_drive_system_level.jl`: 매개변수, 한계와 손실 식, 야코비안 (차분), 기록 6사례,
  케이스 파일 키.
- `docs/simscape-inventory.csv`: 블록 행의 benchmark 칸.

## 테스트 결과

### FEM 액추에이터

`julia --project=. benchmarks/lib_electrical/bench_fem_actuator.jl`: 41/41 통과 (BDF rtol 1e-12, atol 1e-14). 사례별 최대 차이:

| 사례 | 전압 [V] | 전류 [A] | 위치 [mm, deg] | 속도 | 힘 [N] (토크 [N·m]) | 자속 [Wb] |
|---|---|---|---|---|---|---|
| fa_l_position | 9.4e-11 | 2.0e-15 | 9.2e-9 | 1.6e-11 | 3.5e-9 | |
| fa_l_current | 4.5e-9 | 5.2e-14 | 7.4e-9 | 1.8e-11 | 4.2e-8 | |
| fa_l_smooth | 1.2e-8 | 2.1e-15 | 1.2e-8 | 1.7e-11 | 2.3e-9 | |
| fa_l_calculated | 6.8e-11 | 1.4e-15 | 6.0e-9 | 1.1e-11 | 3.6e-9 | |
| fa_l_flux | 1.6e-10 | 3.1e-15 | 1.9e-8 | 3.1e-11 | 8.7e-9 | 5.8e-11 |
| fa_l_free | 0 | 1.4e-8 | 2.9e-8 | 3.3e-8 | 4.8e-8 | |
| fa_r_cyclic | 9.5e-12 | 1.5e-15 | 3.5e-10 | 5.5e-11 | 9.1e-14 | |
| fa_r_smooth | 2.6e-8 | 8.9e-16 | 2.3e-10 | 4.3e-11 | 4.4e-14 | |

판정 한계: 전압 1e-7 V, 전류 1e-9 A, 위치 5e-8 mm (deg), 속도 1e-9, 힘 (토크) 1e-7, 자속 1e-9 Wb. fa_l_free는 모두 1e-7
(기록 크기 0.86 A, 1.5 mm, 0.36 m/s, 7.1 N; Simscape 허용 오차 1e-8). 위치는 속도가 정확한 사례에서도 1e-8 mm 크기로 다르다:
기록 쪽 적분 오차다. 힘과 smooth 전압의 차이는 그 위치 차이를 표 기울기로 옮긴 크기다 (측정 문서 9절의 makima 비교도 8.4e-8 N).

단위 시험 (`packages/NuriNetwork/test/lib_electrical/fem_actuators.jl`): 60 + 7 통과.

### Motor & Drive (System Level)

`julia --project=. benchmarks/lib_electrical/bench_motor_drive_system_level.jl`: 69/69 통과 (BDF rtol 1e-12, atol 1e-14).

| 사례 | 전류 [A] | 속도 [rad/s] | 지연 지령 [N·m] | 한계 [N·m] | 전기 토크 [N·m] | 포트 토크 [N·m] | 소산 전력 [W] |
|---|---|---|---|---|---|---|---|
| md_step | 7.8e-11 | 0 | 1.8e-11 | 0 | 1.8e-11 | 1.8e-11 | 5.5e-10 |
| md_speed | 3.7e-12 | 2.7e-12 | 8.4e-9 | 3.4e-14 | 3.4e-14 | 3.4e-14 | 1.1e-12 |
| md_power | 5.0e-12 | 3.4e-12 | 1.0e-8 | 5.0e-14 | 5.0e-14 | 5.0e-14 | 4.9e-11 |
| md_loss | 3.3e-12 | 3.6e-12 | 1.7e-9 | 2.5e-16 | 1.7e-9 | 1.7e-9 | 3.4e-12 |
| md_loss_torque | 4.4e-13 | 0 | 4.5e-9 | 0 | 2.8e-17 | 3.0e-15 | 3.3e-12 |
| md_efficiency | 3.7e-12 | 1.3e-12 | 1.7e-9 | 1.4e-16 | 1.7e-9 | 1.7e-9 | 5.0e-12 |
| md_envelope | 4.1e-12 | 2.7e-12 | 9.1e-9 | 3.4e-14 | 3.4e-14 | 3.4e-14 | 2.3e-12 |
| md_overtorque | 1.5e-7 | 1.4e-12 | 4.6e-8 | 4.4e-16 | 1.2e-8 | 1.2e-8 | 2.5e-6 |
| md_switch | 2.0e-8 | 0 | 2.2e-9 | 0 | 2.2e-9 | 2.2e-9 | 2.7e-7 |
| md_free | 5.8e-9 | 2.7e-7 | 1.3e-9 | 2.7e-11 | 1.3e-9 | (자유 축) | 4.2e-8 |

판정 한계: 지연 지령·전기 토크·포트 토크 1e-7 N·m, 한계 1e-9 N·m, 전류 5e-7 A, 소산 전력 5e-6 W, 속도 1e-9 rad/s
(md_free 1e-6 rad/s, 기록 크기 100 rad/s). 지연 지령의 차이는 기록 쪽 적분 오차다: md_overtorque의 t = 0.358 s 값은
1차 지연의 해석해 0.0873946045579와 Nuri가 1.5e-13까지 맞고, 기록은 주기마다 같은 1.2e-8 N·m 차이를 보인다.
전류와 소산 전력의 차이는 그 차이를 손실 식 (k T², k = 1220 W/(N·m)²)으로 옮긴 크기다.

단위 시험 (`packages/NuriNetwork/test/lib_electrical/motor_drive_system_level.jl`): 83 + 6 통과.

### 정리 규칙

`julia --project=. -e 'using Test; const ROOT = pwd(); include("test/cleanup.jl")'`: 16965/16965 통과.

## 명세와 다른 점

- Motor & Drive 손실 표 (손실 표, 효율 표 방식)는 아래쪽 속도 끝에서도 끝 값으로 고정한다. Simscape는 ω' < ω_min에서
  2ω_min − ω'로 거울처럼 접어 읽는다 (측정 문서 8절, 정한 결정). 그래서 md_loss, md_efficiency에서 ω' < −400 rad/s인 점의
  전류와 소산 전력은 비교에서 뺐다 (md_efficiency도 같은 표 읽기를 쓰므로 함께 뺐다). 나머지 열은 그 점에서도 비교한다.
- Motor & Drive의 공급 스위치는 Simscape와 같게 **신호 1 (문턱 0.5 위)이 꺼짐, 0이 켜짐**이다. 꺼지면 토크, 전류, 손실이
  0이고 지연 상태는 계속 움직인다. 문턱 값은 측정하지 않아 `switch_threshold=0.5`를 기본으로 두었다.
- Motor & Drive 구동 전압 v가 1e-3 V보다 작으면 전류 식의 분모를 1e-3 V로 둔다. Simscape는 v ≤ 0에서 오류로 멈춘다
  (Newton 반복 중의 v = 0에서 멈추지 않게 하려는 것).
- Motor & Drive에 없는 것: 열 포트와 여러 온도의 표, 전압이 있는 손실 표, 효율 표의 전압 축 (측정 CSV 없음).
- FEM 액추에이터: 홀함수 표 (∂Φ/∂x, Φ)의 i = 0 행이 0이 아니면 펼친 표는 그 행을 그대로 쓴다 (Simscape의 s·Φ(|i|, x)는
  i = 0에서 끊긴다). 측정 표는 모두 0이라 차이가 없다.
- FEM 액추에이터: 공동 에너지 힘 표는 첫 전류부터 적분하고 전류 벡터에 0이 있으면 그 행이 0이 되게 맞춘다 (측정은 0에서
  시작하는 표뿐이다). 회전형의 끝 멈춤, 회전형 자속 표 방식, 주기 축에서 자속 표 방식의 ∂Φ/∂x 끝 점 (주기로 이어 평균)은
  측정하지 않았다 (측정 문서 10절).
- FEM 액추에이터: 자화 저항 기본값을 ∞ (없음)로 두었다. Simscape 기본값은 측정 문서에 없다.
- 기록 비교에서 뺀 점: fa_l_free 단자 전압의 계단 시각 (1 ms) 한 점, md_switch의 스위치 시각 (0.1 s) 한 점의 전류·전기 토크·
  소산 전력·포트 토크 (기록은 사건 뒤 값, 모델 출력은 사건 직전 값), 한계 기록의 t = 0과 md_step의 0–0.02 s (기록이
  갱신되지 않음, 측정 문서 9절).
- md_free는 시작 지연 지령 T_f(0)을 기록의 t = 0 값 0.000999974209045 N·m로 준다 (`initial_torque_N_m`). Simscape 초기화가
  거의 λ ω₀로 정한 값이다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| smooth 힘이 축마다 1차원 makima를 차례로 적용한 값과 1e-2 N 다름 | Simscape smooth는 쌍삼차 Hermite이고 혼합 기울기를 따로 만든다 | 기존 `SHGridSurface` (유체 갈래)의 혼합 기울기 규칙 (네 칸 혼합 차분의 makima 가중 평균)을 옮겨 5e-12 N까지 맞춤 | 해결 |
| smooth 전압 (홀함수 ∂Φ/∂x 표)이 5e-4 V 다름 | i = 0 행이 모두 0이라 그 행의 위치 방향 가중치 합이 0이다. Simscape는 이때 혼합 기울기를 0으로 둔다 | 가중치 합이 0인 방향이 있으면 혼합 기울기 0 (기록의 절점 기울기에서 역산) | 해결 |
| fa_l_current의 t = 0, 1 s 전압이 0.15 V 다름 | 구간 선형 파형의 기울기가 끝 시각에서 0이다 | 시험 회로의 전류 직선을 [−1 s, 끝 + 1 s]로 늘림 | 해결 |
| 계단·스위치 시각 한 점의 차이 | 기록은 사건 뒤 값, Nuri 출력은 사건 직전 값 | 그 한 점만 비교에서 뺌 (다른 열과 다음 점은 비교) | 우회 |
| md_overtorque 지연 지령 4.6e-8 N·m 차이 | 기록 쪽 적분 오차 (해석해와 Nuri가 1.5e-13까지 맞음) | 판정 한계 1e-7 N·m, 전류·손실은 손실 식으로 옮긴 크기 | 받아들임 |
| md_free 시작 지연 지령 | Simscape 초기화가 T_f(0) ≈ λ ω₀를 골랐다 | `initial_torque_N_m`에 기록 값을 줌 | 우회 |

## 질문

없음
