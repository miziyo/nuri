# 501n, 504d 독립 적분 코드 (참고용)

탐침 확인에 쓴 비교 코드다. 줄여 쓴 임시 코드라서 AGENTS.md의 코드 규칙을 따르지 않는다. 제품 코드가 아니다.
언어는 Julia이고, 물성은 NuriNetwork의 `DEFAULT_TWO_PHASE_FLUID`를 쓴다. 저장소 루트에서 실행한다.

    julia --project=. scratch/501n_three_zone_reference/three_zone_run.jl Z1 Z2 probe_G2
    julia --project=. scratch/501n_three_zone_reference/receiver_accumulator_run.jl
    julia --project=. scratch/501n_three_zone_reference/receiver_accumulator_residuals.jl

| 파일 | 내용 |
|---|---|
| three_zone_properties.jl | CSV 읽기, 물성 함수 |
| three_zone_model.jl | 영역 물성 `zone`, 유체 열전달 계수 `hfl`, 영역 길이 `solz`, `vstar`, 마찰 `loss`, 평균 엔탈피 `havg` |
| three_zone_integrate.jl | 열량과 포트 `parts`, 상태 13개의 미분 `rhs`, 시작값 `init`, Radau 5차 `integrate`, 기록 비교 `compare` |
| three_zone_run.jl | 경우별 매개변수. 인자: Z1, Z2, probe_K1, K4, E1, E2, C1, R1, N1, W1, G1, G2 (모두 probe_를 붙인다) |
| receiver_accumulator_base.jl | 504d 물성 함수, 매개변수 |
| receiver_accumulator_run.jl | RA1, RA2의 적분 (고전 RK4, 상태 5개). 식은 `rhs`에 있다 |
| receiver_accumulator_residuals.jl | 504d 탐침 16개의 식별 잔차 |
| receiver_accumulator_RA*_log.csv | RA1, RA2의 촘촘한 Simscape 기록 (12자리) |

- 3-Zone 입력: `benchmarks/data/simscape_lib_fluid_systems_three_zone_pipe_2p_*.csv` (비교용. 적분은 유량과 환경 온도만 쓴다).
- 504d 적분은 나가는 포트의 유량을 기록에서 읽어 보간한다. 포트 운동량 식은 이 코드에 없다.
- 환경 변수: `TOL` (걸음 오차, 기본 1e-6), `EPSW` (없는 영역의 벽 온도 바닥값, 기본 1e-6).
- probe_R1은 56 s 근처에서 걸음이 너무 작아져 끝나지 않는다.