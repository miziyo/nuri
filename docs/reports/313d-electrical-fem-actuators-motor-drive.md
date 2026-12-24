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
