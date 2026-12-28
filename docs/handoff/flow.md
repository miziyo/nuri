# 유동 이어서 하기

몸 둘레의 흐름, 자유 수면, OpenFOAM 튜토리얼을 다룬다. 난류는 [turbulence.md](../turbulence.md), 관 안의 흐름과 1D-3D 잇기는 [step-and-coupling.md](step-and-coupling.md)에 있다.
[인수인계 첫 문서](../handoff.md)에서 나눈 문서다 (2026-12-26). 경로는 저장소 폴더를 기준으로 적었다.

## 유동 정확도 (물체 둘레의 흐름)

물체의 표면으로 칸을 자르는 풀이가 기본이다 (작업 254, 보고서 `docs/reports/254-flow-around-bodies.md`, 코드 `cut_body.jl`). 케이스 키는 `[grid] body_surface` (`"cut"`, `"smooth"`)다.
- **DFG 결과:** 3D-1Z 옥트리 H/64, 2D-2 균일 H/96, 3D-3Z 옥트리 H/96이 합격했다. **3D-3Z H/64는 불합격이다** (c_D,max +4.1%, c_L,min −0.050). 2D-2 H/64의 양력은 −5%다.
- **전의 풀이 (BDIM, `"smooth"`)로 푸는 경우:** 움직이는 물체, 온도나 미는 힘, 비스듬한 유입, 열린 면이 둘이 아닌 상자, 물체의 끝이 영역의 면과 같은 자리인 경우. 1차 정확도라 H/64에서 항력 2~4%, 양력 15%쯤 틀린다. BDIM의 식을 바꾸는 시험은 되풀이하지 않는다 (작업 107d).
- **칸 수는 툴이 고른다** (작업 107e, 보고서 `docs/reports/107e-flow3d-auto-resolution.md`). 옥트리에서 몸의 가장 얇은 변에 칸 32, 24, 16개 가운데 예상 시간이 `max_hours` (기본 0.5시간) 안인 가장 큰 수를 고른다. 30개보다 적으면 `grid.resolution` 경고를 남긴다. 예상 시간의 상수는 `octree_resolution.jl` 맨 위에 있다. 풀이가 빨라지면 함께 고친다.
- **다음 후보:** 움직이는 물체와 온도가 있는 흐름에도 잘린 칸을 쓰기, 가는 격자를 빠르게 풀기 (칸 크기마다 다른 시간 간격).
- **시험 방법:** 얇은 옥트리 격자의 DFG 2D-1 (`benchmarks/long_flow3d_octree.jl dfg2d`)은 약 2분이다. 먼저 이것으로 고르고, 3D는 마지막에 확인한다. Re 20과 Re 100을 함께 본다.
- 클라우드에서 1시간이 넘는 계산은 중간에 끊긴다. 2분마다 상태를 저장하고 이어 푼다.

## 자유 수면 이어서 하기 (작업 108e 다음, 2026-12-22)

먼저 읽을 것: `docs/reports/108-flow3d-free-surface.md`, `docs/reports/108b-flow3d-inflow-outflow.md`, `docs/reports/108c-flow3d-floating-body.md`, `docs/reports/108d-flow3d-surface-tension.md`, `docs/reports/108e-flow3d-waves.md`, `packages/NuriFlow3D/src/free_surface.jl` (`step!`의 설명), `vof_transport.jl`, `floating_body.jl`, `surface_tension.jl`, `waves.jl`.

지금 되는 것: 케이스 파일에 `[free_surface]`로 물의 처음 자리만 적으면 닫힌 수조의 댐 붕괴와 출렁임을 푼다. 예: `examples/flow3d/dam_break_obstacle.toml`.
`[boundary]`의 `liquid_inflow`와 `open`으로 수로, 위어, 물 채우기를 푼다. 예: `examples/flow3d/broad_crested_weir.toml`, `tank_filling.toml`. 물의 깊이가 변하면 `level` 대신 `follow_surface = true`를 쓴다 (`level`이 물보다 낮으면 바닥에 빠른 물줄기가 생긴다).
`[floating]`에 도형과 `density`를 적으면 물에 떠서 밀리고 기우는 강체를 푼다. 예: `examples/flow3d/floating_crate.toml`.
크기가 작으면 (Bond 수 < 1000) 표면 장력을 저절로 켠다. 물 도형에 `velocity`로 처음 속도를 준다. 예: `examples/flow3d/drop_splash.toml`.
경계에 `wave`와 `absorb`를 적으면 규칙파를 만들고 흡수한다. 예: `examples/flow3d/crate_in_waves.toml`.

다음 작업 (이 순서를 추천한다):

1. 규칙파 속의 떠 있는 몸을 이론과 비교하기: 상하 운동의 크기 (RAO)를 Capytaine과 비교한다. 계수를 구하는 법은 `benchmarks/capytaine/`에 있다.
2. 옥트리 위 자유 수면 (수면 근처만 가는 칸).
3. 몸의 표면에서 90°가 아닌 접촉각. 영역의 `"wall"` 면에서는 된다 (작업 195d, `contact_angle_deg`). 시작할 곳: `surface_tension.jl`의 `contact_rise`.
4. **떠 있는 몸 넓히기:** 계류 줄, 벽과의 충돌, 몸 여러 개.
   - 나중에 한다 (2026-12-23). 파도 위의 상자는 떠내려가므로, 오래 해석할 일이 생기면 줄부터 한다.
   - 시작할 곳: `floating_body.jl`의 `push_body!` (중력을 주는 곳에 줄의 힘과 모멘트를 더한다), `free_surface_case.jl`의 `floating_from_table`. `FloatingBody`는 지금 하나만 받는다 (`FreeSurfaceSimulation.floating`).
   - 합격 기준 제안: 물 없이 용수철 줄에 달린 몸의 주기가 이론과 1% 안, 물에 뜬 몸의 평형 줄 힘이 이론과 5% 안.

주의점:

- 수송에서 바람 위쪽은 속도가 아니라 **질량 유량의 부호**로 고른다. 속도로 고르면 물보라에서 발산한다.
- 물·공기 사이에는 기울기 보정을 쓰지 않는다 (`SIMILAR_DENSITY_RATIO`).
- 압력은 φ/Δt라서 Δt를 갑자기 아주 작게 줄이면 압력이 튄다. `run_free_surface!`처럼 남은 시간을 둘로 나눈다.
- 저장하는 속도는 면 평균 (유량/h²)이다. 몸에 일부 가린 면에서 유체의 진짜 속도는 u/A다. 운동량은 u/A로 나른다 (`restore_open_velocity!`). A를 단계마다 다시 곱하면 둥근 벽에서 물이 느려진다.
- 떠 있는 몸의 덮인 비율 s는 면의 넓이가 아니라 **면을 가운데 둔 칸의 부피**로 잰다. 넓이로 재면 평평한 바닥이 면을 지날 때 부력이 뛴다 (잠긴 깊이 오차 4%).
- 떠 있는 몸에 잘린 수면 칸은 `settle_liquid!`가 물 부피를 맞춘다. 빼면 상자가 5 cm 내려갈 때 수조 물의 0.4%가 사라졌다.
- 몸의 압력 힘과 발산 식의 몸 속도 항은 같은 배열 (`FloatingBody.coupling`)을 쓴다. 한쪽만 바꾸면 대칭이 깨져 켤레 기울기법이 멈추지 않는다.
- 뜬 공의 감쇠 기준은 `benchmarks/data/flow3d/heave_decay_linear.csv` (Capytaine)다. 논문의 LPF0 식은 첫 골에서 9%쯤 틀리므로 쓰지 않는다.
- 비스듬한 칸의 곡률은 포물면과 이웃 평균을 섞는다 (`measure_curvature!`). 하나만 쓰면 떨리는 물방울이 발산하거나 가짜 속도가 커진다. 고치면 `capillary` 벤치마크 (약 30초)를 꼭 다시 돌린다.
- 표면 장력을 켜면 압력의 면 밀도가 운동량의 밀도와 같아야 한다. 다르면 정지한 물방울이 저절로 움직인다.
- 격자를 코드에서 직접 만들 때는 칸 수를 2로 여러 번 나뉘게 고른다 (예: 32의 배수). 262칸은 256칸보다 5배 느렸다.
- 완화 구역에서 부피 비율을 섞지 않는다. 물기둥의 높이를 맞춘다 (`relax_level!`). 더하고 뺀 물은 `entered_volume`, `left_volume`에 센다.
- OpenFOAM interFoam과 비교할 때 벽 조건을 맞춘다. 점착 벽 interFoam은 바닥 첫 칸 전체가 느려져 상자 앞 압력 분포가 달라진다.
- 다시 계산하는 시간: 장애물 벤치마크는 스레드 4개로 약 6분, 뜬 공 (`heave`)은 약 5분, interFoam은 한 프로세스로 약 25분이다.

## OpenFOAM 튜토리얼 이어서 하기 (작업 195 다음, 2026-12-24)

목표 (사용자): OpenFOAM의 기본 열유체 튜토리얼을 Nuri가 모두 푼다. 튜토리얼마다의 상태와 만들 순서는 [`openfoam-tutorials.md`](../openfoam-tutorials.md)에 있다.

- 지금: 37개 맞음 (날개, 도는 영역의 혼합기, 둑을 넘는 물, 점탄성 유체의 관로, 물·공기·고체의 히터, 혼합기, 공동 3종, Bénard 대류, 댐 붕괴 2종, 규칙파 2종, 흔들리는 수조, 모세관, 뜬 몸, 플랜지, 변하는 점성, 다공질 네모, 충격파 4종, 난류 12종, 층류 elbow), 1개 맞지 않음 (`hotRadiationRoom`), 3개는 OpenFOAM을 기준으로 쓸 수 없음 (`hotRoom` 3개). 기능이 없어 풀지 못하는 것은 없다. 보고서 `docs/reports/195-openfoam-tutorials.md`, `195b-viscosity-and-porous.md`, `195c-waves-flange-shocks.md`, `195d-sloshing-and-capillary.md`, `195e-turning-and-fixed-bodies.md`, `195f-water-air-solid-heat.md`, `195g-viscoelastic-fluid.md`, `195h-weir-inflow.md`, `195i-airfoil-and-mixer.md`.
- 난류는 [turbulence.md](../turbulence.md)에서 이어서 한다. 코드는 `internal_*.jl`과 `turbulence_model.jl`이다.
- 새 기능: 상자 유동의 온도와 부력 (`box_heat.jl`, `box_heat_case.jl`). 균일 격자와 층류만 된다. 몸은 단열이다. 예: `examples/openfoam_tutorials/benard_cells.toml`.
- 2D 문제는 두께 방향으로 칸 1겹을 쓴다 (보고서 252). 그 축의 두 면이 모두 대칭이어야 하고, 아니면 `check_single_layers`가 오류를 낸다.
- 칸을 훑는 반복문은 `threaded_rows`처럼 줄 단위로 쓴다. 세 번호의 `CartesianIndices`로 훑으면 약 3배 느리다.
- 변형 속도에 따라 변하는 점성 (`[viscosity_model]`, `box_viscosity.jl`)과 다공질 구역 (`[[porous]]`, `box_porosity.jl`)도 균일 격자에서 푼다. 예: `examples/openfoam_tutorials/offset_cylinder.toml`, `porous_blockage.toml`.
- 압축성 유동 (`[gas]`, `compressible.jl`): 점성이 없는 이상 기체. 균일 격자, 잘린 칸. 예: `examples/openfoam_tutorials/forward_step.toml`. 점성, 난류, 옥트리는 없다.
- 떠 있는 몸의 축 (`[floating] pivot`). 예: `examples/openfoam_tutorials/floating_object.toml`.
- 흔들리는 닫힌 수조 (`[tank_motion]`, `tank_motion.jl`)와 접촉각 (`[free_surface] contact_angle_deg`, `"wall"` 면만). 예: `examples/openfoam_tutorials/sloshing_tank.toml`, `capillary_rise.toml`.
- 움직이는 몸과 멈춘 몸 (`[motion]`과 `[fixed_geometry]`, `body.jl`의 `FixedBody`), 도는 몸의 모멘트 (`body_torque.jl`). 균일 격자만 된다. 예: `examples/openfoam_tutorials/mixer_vessel.toml`.
- 물, 공기, 고체가 맞닿은 상자의 열전달 (`[[zone]]`, `zone_heat.jl`, `zone_heat_case.jl`): 층류, 상자로 된 구역, 온도에 따라 밀도가 변하는 기체, 접촉 열저항. 고체의 전도도 명시적으로 풀어서 구리처럼 열이 빨리 퍼지는 재료에 가는 칸을 쓰면 느리다. 예: `examples/openfoam_tutorials/multi_region_heater.toml`.
- 점탄성 유체 (`[polymer]`, `box_viscoelastic.jl`), 되풀이되는 경계 (`"periodic"`), 유체를 미는 힘 (`[driving]`): 균일 격자의 상자 유동만 된다. 몸, 온도와 함께 풀지 않는다. 예: `examples/openfoam_tutorials/planar_poiseuille.toml`.
- **다음 작업:** (1) 난류가 필요한 튜토리얼과 `icoFoam/elbow`는 난류를 맡은 작업 (137c, 196)이 한다. (2) 점성이 크거나 열이 빨리 퍼지는 문제의 속도: 확산을 명시적으로 풀어 시간 단계가 h²/ν에 묶인다. 시간의 4분의 3은 압력 풀이다.
- 주의: 균일 격자의 몸 (BDIM)은 시간 간격이 짧을수록 두꺼워진다. 점성이 큰 흐름에서 차이가 난다 (`offsetCylinder` 압력 강하: 간격을 8분의 1로 하면 226 → 243). 옥트리는 `wall_share`로 이 문제를 없앴다. 균일 격자에는 아직 없다.
- 방법: `benchmarks/openfoam/tutorials.sh`에 튜토리얼을 더하고, 칸을 나눈 OpenFOAM 풀이를 기준으로 `long_openfoam_tutorials.jl`에 비교를 더한다. 풀어 보지 않은 것을 "맞음"으로 적지 않는다.
- 주의: 자연 대류는 정상 해가 여러 개일 수 있다. 소용돌이 수를 먼저 맞추고 비교한다.

## 경계 접근과 자연대류 속도 (2026-12-27)

- 유입과 역류 때 격자 밖 이웃을 읽지 않도록 했고, 난류 계산의 벽 마찰과 대류 상한을 점검했다. 얇은 격자의 대칭 경계에서는 크기가 맞는 배열의 z 평면만 한꺼번에 처리한다.
- [108b·137·252 후속 보고서](../reports/252-flow-boundaries.md)에 범위와 재현 방법이 있다. 합친 코드의 Linux 유동 시험 8,958개가 통과했다. 자연대류 두 격자의 합산 시간 중앙값은 22.15초에서 14.89초로 줄었다. 같은 격자끼리 끝 시각의 속도·압력·온도 데이터가 일치했다.
- 긴 비교의 남은 문제는 탱크의 정상 상태 도달 여부와 복사실의 열전달이다. `long_openfoam_radiation.jl light room`의 4건은 원본과 난류 수정본에서 모두 실패했다. 복사만 계산할 때 통과하므로 흐름과 온도를 함께 푸는 조건부터 확인한다.
