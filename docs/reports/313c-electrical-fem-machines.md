# 313c 보고서

FEM 표 기계 세 블록 (FEM-Parameterized PMSM, Synchronous Machine, Induction Machine (Squirrel Cage, Wound Rotor))을 PC
측정 문서 `docs/problems/313c-pc-probe.md` 1, 3, 4, 5, 8, 9절과 기록 `fp_*` 14개, `fs_*` 3개, `fi_*` 5개에 맞춰 만들었다.

## 구현한 것

- `packages/NuriNetwork/src/lib_electrical/fem_tables.jl`: FEM 표 공통 도구.
  - `FEMTable`: N차원 격자 표. 보간은 `:linear`, `:smooth` (수정 Akima, 1차원은 기존 `ee_makima_slopes`를 쓰고 여러 축은
    3차 Hermite 기저의 곱과 교차 미분). 표 밖은 `:linear` (smooth는 끝 마디 기울기) 또는 `:clamp`. 주기 축은 첫 값부터
    주기 (마지막 − 첫 값)로 접고, smooth는 주기로 이어 붙인 점으로 기울기를 정한다.
  - `fem_interpolate`, `fem_gradient` (보간식의 기울기), `fem_grid_derivative` (격자점 차분, 주기 축은 양 끝도 중앙 차분),
    `fem_akima_grid_derivative` (유도기의 원래 Akima 기울기 표), `fem_polar_to_dq_derivatives` (I = 0 줄 복사),
    `fem_park`, `fem_inverse_park`, `fem_park_rule` (Park 규칙 4종), `fem_nested_array` (케이스 파일 중첩 배열),
    `fem_solve` (작은 연립식; NuriNetwork는 LinearAlgebra에 의존하지 않는다).
- `fem_pmsm.jl`: `FEMParameterizedPMSM`. 상태 (i_a, i_b, i_c, ω, θ), 상 전압 v = R i + M(x) di/dt + e(x)를 3×3으로 푼다.
  표 방식 8종 (`:mutual_2d` 기본, `:sine_2d`, `:derivative_3d`, `:derivative_4d`, `:flux_dq`, `:flux_dq_polar`, `:flux_a`,
  `:flux_a_polar`), 공동 에너지 토크 (Φ_θ 사다리꼴 적분, i = 0에서 0), 철손 3종 (`:empirical`, `:coefficients`,
  `:speed_table`, 토크만 줄임), Park 규칙 4종, Y (중성점 포트) / 델타 결선. 식 확인용 공개 함수
  `fem_pmsm_electrics`, `fem_pmsm_phase_voltages`, `fem_pmsm_torque_N_m`, `fem_pmsm_iron_losses`.
- `fem_synchronous_machine.jl`: `FEMParameterizedSynchronousMachine`. A상 자속 표 (I, β, I_f, θ)에서 격자 번호 1/3 주기
  이동으로 λ_d, λ_q, 계자 자속 λ_f = λ_d(I_f) − λ_d(0)을 만들고 (i_d, i_q, i_0, I_f) 4×4 식을 푼다. 계수 표 철손, Y/델타,
  펼친 포트 (a, b, c, n, f+, f−, R, C). 공개 함수 `fem_synchronous_electrics`, `fem_synchronous_voltages`,
  `fem_synchronous_torque_N_m`, `fem_synchronous_iron_losses`.
- `fem_induction_machine.jl`: `FEMParameterizedInductionMachine` (`rotor=:squirrel_cage` / `:wound`), 생성 함수
  `FEMParameterizedInductionMachineSquirrelCage`, `FEMParameterizedInductionMachineWoundRotor`. 회전자 자속 기준 dq 식, 상태
  (i_ds, i_qs, i_dr, θ_e, ω, θ). 자속 표는 0에서 시작하면 음의 전류로 대칭으로 늘리고, 미분 표는 원래 Akima 기울기를 직선
  보간 (끝 값 고정). dλ_dr/dt는 λ_dr 식의 시간 미분 (Λ_d와 L_σ 보간식의 기울기). 회전자 저항 주파수 표는 미끄럼 식과 구간마다
  함께 푼다 (`fem_induction_slip`). 공개 함수 `fem_induction_rates`, `fem_induction_fluxes`, `fem_induction_torque_N_m`.
- `case_registry_313c.jl`: `fem_parameterized_pmsm`, `fem_parameterized_synchronous_machine`,
  `fem_parameterized_induction_machine_squirrel_cage`, `fem_parameterized_induction_machine_wound_rotor`.
- `index.jl` 끝에 include 5줄과 export 한 줄 (`FEMTable, FEMParameterizedPMSM, FEMParameterizedSynchronousMachine,
  FEMParameterizedInductionMachine`).
- 기록 비교: `benchmarks/lib_electrical/fem_pmsm_fixtures.jl`, `bench_fem_pmsm.jl`, `fem_synchronous_fixtures.jl`,
  `bench_fem_synchronous_machine.jl`, `fem_induction_fixtures.jl`, `bench_fem_induction_machine.jl`.
- 단위 시험: `packages/NuriNetwork/test/lib_electrical/fem_pmsm.jl` (표 도구 포함), `fem_synchronous_machine.jl`,
  `fem_induction_machine.jl`. 폴더 `index.jl` 끝에 include 3줄.
- `docs/simscape-inventory.csv`: FEM-Parameterized PMSM, Synchronous Machine, Induction Machine 두 행의 benchmark 칸.

### 기록과 비교하는 방법

- PMSM, 동기기 기록은 상 전류 (와 계자 전류)를 이상 전류원으로 곧게 바꾼 사례다. Nuri 회로망에서 이상 전류원을 유도 상태
  (상 전류)에 바로 이으면 상태가 입력에 묶여 풀 수 없으므로, 기록 시각마다 기록 전류와 기울기 (끝 − 처음)/1 s, 각 ωt를
  부품 식 (state_derivatives!가 쓰는 같은 함수)에 넣어 상 전압, 계자 전압, 토크, 철손을 비교했다. 단위 시험은
  state_derivatives!의 결과가 이 전압 식을 만족하는지 따로 확인한다. 전압원 사례 fp_2d_sine은 회로망을 풀어 비교했다.
- 유도기 기록은 후진 오일러 10 us 로컬 풀이기라 파형에 1 % 정도의 수치 오차가 있다 (측정 문서 9절). (1) 기록 점마다 기록
  상태와 단자 전압을 부품 식에 넣어 자속, 토크, 미끄럼, 동손, 상태 미분 (기록의 후진 차분 = 후진 오일러의 f(x_n))과 회전자
  식을 비교하고, (2) 원천 임피던스를 넣은 회로를 BDF로 풀어 파형을 비교했다.

## 테스트 결과

실행: `julia --project=. /tmp/w313c/one_run.jl <시험 파일>` (REPO = 작업 트리), `julia --project=. benchmarks/lib_electrical/bench_*.jl`,
`julia --project=. -e 'using Test; const ROOT = pwd(); include("test/cleanup.jl")'`.

| 시험 | 결과 |
|---|---|
| test/lib_electrical/fem_pmsm.jl | 표 도구 25, PMSM 101, 케이스 키 5 통과 |
| test/lib_electrical/fem_synchronous_machine.jl | 48, 케이스 키 4 통과 |
| test/lib_electrical/fem_induction_machine.jl | 105, 케이스 키 5 통과 |
| bench_fem_pmsm.jl | 61 통과 |
| bench_fem_synchronous_machine.jl | 21 통과 |
| bench_fem_induction_machine.jl | 106 통과 |
| test/cleanup.jl | 통과 |

Simscape 기록과의 최대 차이 (열마다 (최대 차이)/(기록 최대 크기, 1 이상)):

| 사례 | 방법 | 최대 차이 | 판정 한계 |
|---|---|---|---|
| fp_2d, fp_2d_table, fp_2d_loss | 식 | 6.9e-9 (전압), 토크 3e-12, 철손 1.5e-12 | 1e-7 |
| fp_3d, fp_4d | 식 | 3.9e-12 | 1e-7 |
| fp_dq, fp_dq_polar, fp_a, fp_a_polar, fp_dq_park | 식 | 2.5e-9 | 1e-7 |
| fp_dq_loss, fp_dq_loss_speed | 식 | 9.0e-9 (전압), 철손 1.8e-12 | 1e-7 |
| fp_dq_smooth | 식 | 토크 3.6e-3, 전압 4.2e-4 | 판정 제외 |
| fp_2d_sine | 회로 풀이 (BDF 1e-8) | 7.1e-8 | 1e-6 |
| fs_stator, fs_field, fs_loss | 식 | 8.1e-12 (계자 전압은 권장안 영역 제외) | 1e-7 |
| fi_squirrel, fi_frequency, fi_free, fi_wound | 식 | 8.0e-8 (회전자 식), 자속 1.7e-11, 토크 3.4e-11 | 1e-6 |
| 같은 네 사례 | 회로 풀이 (BDF 1e-7) | 6.9e-3 (fi_wound i_dr), 토크 5.1e-3 | 1e-2 |
| fi_smooth | 식 | 자속 4.8e-3, 토크 1.7e-2 | 판정 제외 |

- 유도기 회로 풀이의 한계 1e-2는 기록 자체의 수치 오차 (간격 10 us ↔ 20 us에서 0.6–0.9 %, 측정 문서 9절)를 근거로 했다. 같은
  사례의 식 비교가 8e-8 이하이므로 0.3–0.7 %의 차이는 기록의 후진 오일러 오차로 본다. t = 0 점은 뺐다 (아래).
- 동기기 계자 전압의 권장안 영역 (한 주기로 접은 각 > 45도)에서의 차이는 참고로 찍는다: fs_stator 0.17 V, fs_field 0.33 V,
  fs_loss 1.1 V. 이 영역에서 Simscape 꼴 (∂λ_f/∂θ 표를 1/3 주기 + 격자 두 칸까지만 두고 한 주기로 접어 끝 값 고정)로 바꿔
  보면 fs_loss는 전 구간 2.5e-11 V로 맞고, fs_stator·fs_field는 θ = 90, 270, 360도의 주기 경계 점만 다르다 (측정 문서 8절
  동작 확인).
- 수렴 차수: 해당 없음 (표 보간과 기록 비교).

## 명세와 다른 점

- **A상 자속 표의 각 (PMSM `:flux_a`, `:flux_a_polar`, 동기기)**: 측정 문서 8절 권장안대로 등간격이고 구간 수가 3의 배수 (7점
  이상)인 각만 받고, 아니면 `ArgumentError`를 낸다. 받은 표에서는 Simscape와 같다.
- **동기기 계자 전압의 각 항 ∂λ_f/∂θ**: 권장안대로 다른 미분 표처럼 1/3 주기로 접는다. Simscape는 한 주기로 접어 (1/3 주기 +
  격자 두 칸) 뒤를 끝 값으로 고정한다. 그래서 fs_stator, fs_field, fs_loss의 계자 전압은 한 주기로 접은 기계각이 45도 이하인
  점만 비교했다 (0이 아닌 주기 경계 θ = kP 점도 뺐다; 측정 문서 9절의 θ = 360도 점 차이와 같은 원인).
- **유도기 t = 0**: Simscape는 처음 i_d = 1 A를 주고 시작 풀이가 (i_ds, i_qs, i_dr)과 원천 인덕터 전류를 정했다. Nuri에서는 기록
  t = 0 값을 시작값 키워드로 주었다. t = 0의 단자 전압은 시작 풀이의 di/dt (원천 L)에 달려 있어 다르므로 (−2.08 V ↔ 0 V) t = 0
  점은 비교에서 뺐다.
- **철손 표의 β 축**: 주기로 접지 않고 끝 값으로 고정한다 (시험 표가 −180도와 180도에서 값이 다르다).
- **ω = 0의 철손 토크**: T_e = T − P/(ω + sgn ω · 1 rad/s)에서 ω = 0은 +1 rad/s로 나눈다.
- **PMSM 중성점**: Y 결선은 중성점 포트를 늘 둔다. 중성점을 아무 데도 잇지 않으면 공통 전압이 정해지지 않는다. 유도기는 영상
  전류가 없다 (뒤쪽 단자를 회로에 이어야 한다). 둘 다 docstring에 적었다.
- **유도기 smooth의 미분 표**: 측정하지 않았으므로 보간 방식과 관계없이 원래 Akima 기울기 표를 직선 보간한다.
- **없는 것**: 열 포트, 표 밖 오류 선택지, PMSM 개방 권선, 동기기 펼치지 않은 포트, 유도기 권선비 (1로 둠)와 영상분.
  모두 측정 문서 10절에서 재지 않은 항목이다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 합친 뒤 NuriDiagram 블록 목록에서 FEM 기계 네 블록이 빠짐 | 표 키워드가 꼭 필요해 기본 키워드로 만들어지지 않았다 | parameterization마다 상수 인덕턴스 선형 기계의 예시 표를 기본으로 둠 (표 키워드를 하나도 주지 않을 때만, 일부만 주면 예전처럼 오류) | 해결 |
| 전류원 사례를 회로망으로 풀 수 없음 | 이상 전류원이 유도 상태 (상 전류)를 바로 정해 상태가 입력에 묶인다 | 기록 전류·기울기를 부품 식에 넣어 비교, 단위 시험에서 state_derivatives!와 같은 식임을 확인. 전압원 사례 (fp_2d_sine)와 유도기는 회로망으로 풂 | 우회 |
| fp_dq_smooth가 3.6e-3 다름 | 토크 표가 (i_d, i_q)의 쌍선형 함수인데 격자 각 (t = 0, θ = 0)에서 읽은 값도 기록과 1.5e-3 N·m 다르다. 어떤 보간이든 격자 각에서는 표 함수 값을 내므로 기록 쪽 문제로 본다 (측정 문서 9절도 이 CSV는 비교하지 않았다) | 판정 제외, 사유를 bench 머리글에 적음 | 받아들임 |
| fi_smooth 자속이 수정 Akima와 4.8e-4 Wb (표 안), 4.8e-3 (표 밖) 다름 | 측정 문서는 MATLAB `makima`와 3.7e-12로 맞았다고 했다. 2차원 순차 보간 (두 순서), 교차 미분 Hermite (네 가지), 원래 Akima, 3차 외삽, 대칭 확장 대신 전류 절댓값 읽기를 모두 시험했으나 맞지 않았다. i_qs ≈ 0 둘레의 곡률이 13 % 크다 | 판정 제외. 선형 보간 네 사례는 식 비교 8e-8 | 결정 대기 |
| 유도기 원천 전압이 원천 파형과 다름 | Voltage Source (Three-Phase) 기본 임피던스 (단락 용량 1 MVA, X/R 15) | 기록 v, i로 R = 8.0488e-4 Ohm, L = 3.843e-5 H를 맞춰 확인 (잔차 4e-10 V), Inductor (직렬 저항)로 둠 | 해결 |
| 원천 인덕터의 기본 병렬 전도도 1e-9 S에서 단자 전압이 한 점씩 튐 | 출력 보간에서 v = (i_L − i_m)/G가 상태 오차를 1e9배 키운다 | 병렬 전도도 0. 원천 L과 기계 전류가 직렬인 종속 상태는 회로망의 종속 상태 줄이기로 풀린다 | 해결 |
| i_ds, i_dr 각각의 후진 차분이 부품의 di/dt와 맞지 않음 (합은 2.6e-8로 맞음) | Simscape의 미분 변수는 (i_d, i_qs, λ_dr) 쪽이라 i_ds, i_dr의 후진 차분은 h 크기만큼 다르다 | 합 di_d/dt와 회전자 식 v_dr = R_r i_dr + Δλ_dr/h로 비교 | 해결 |
| 후진 오일러를 흉내 내 (BDF 1차, 최대 간격 10 us) 기록 오차까지 맞추려 함 | 느슨한 허용 오차에서 Newton이 엉뚱한 점을 지나 인덕턴스 행렬이 특이해지거나 더 멀어졌다 | 버림. 정확한 BDF 풀이와 식 비교로 나눔 | 우회 |
| 동기기 계자 전압이 기계각 45–90도에서 다름 | 측정 문서 8절 동작 (권장안과 다름) | 비교 영역을 나누고 Simscape 꼴을 따로 확인 | 해결 |
| 손실 표 사전을 받는 줄에서 MethodError | 생성자의 지역 변수 이름 `pairs`가 `Base.pairs`를 가렸다 | 이름을 `pole_count`로 바꿈 | 해결 |

## 질문

- fi_smooth: 2차원 smooth 자속 보간이 기록과 맞지 않는다 (표 안 4.8e-4 Wb). 측정 문서 9절은 `makima`와 3.7e-12 Wb로 맞았다고
  한다. PC에서 `griddedInterpolant(…, 'makima')`를 어떤 격자 (대칭으로 늘린 표인지, 원래 표에 전류 절댓값을 넣었는지)로 비교했는지
  알려 주면 맞출 수 있다. 같은 이유로 fp_dq_smooth CSV도 한 번 다시 받거나 확인해 주면 좋겠다.
- PMSM·동기기의 전류원 사례는 식 비교만 했다. 회로망 비교가 필요하면 PC에서 같은 표로 전압원 사례를 기록해 주면 된다.
