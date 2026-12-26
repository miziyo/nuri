# STEP, 관 속 흐름, 열전달, 1D-3D 잇기 이어서 하기

STEP 가져오기, 관과 부품 속의 흐름, 유체와 고체의 열전달, 1D 회로와 3D 부품 잇기를 다룬다. 난류의 상태와 다음 후보는 [turbulence.md](../turbulence.md)가 원본이다.
[인수인계 첫 문서](../handoff.md)에서 나눈 문서다 (2026-12-26). 경로는 저장소 폴더를 기준으로 적었다.

## STEP CAD 이어서 하기 (작업 135 다음, 2026-12-23)

먼저 읽을 것: `docs/reports/135-transient-circuit-with-3d-part.md`와 `128-circuit-with-3d-part.md` (다음 작업 1), `133-coarse-pressure-drop.md`와 `122-jet-openfoam-comparison.md` (다음 작업 2), `126-conjugate-heat-transfer.md`, `125-internal-flow-heat.md`, `124-shorter-first-run.md`, `123-faster-steady-flow.md`, `121-octree-slanted-ports-and-jets.md`, `120-internal-flow-octree.md`, `117-wider-internal-flow.md`, `119-rotating-wall-torque.md`, `118-remaining-step-forms.md`, `109-step-import.md`, `115-internal-flow-ports.md`, `docs/reports/116-solid-solve-cost.md`, `docs/reports/114-true-peak-stress.md`, `113-local-solid-refinement.md`, `112-stress-near-cut-elements.md`, `111-cad-face-conditions.md`. 배경이 필요하면 `110-cut-mesh-edges.md`.

지금 되는 것:

- `[geometry]`에 `step = "파일.step"`을 쓰면 열전도·구조·유동·격자 케이스가 그 형상을 푼다.
- STEP은 거울 배치, 이어 붙인 곡선, 간격 띄운 곡선, 다른 파일을 가리키는 조립품, 빈틈없이 닫힌 곡면 모형도 읽는다 (작업 118). 부품 파일은 조립품 파일과 같은 폴더에 둔다. 틈이 있는 곡면과 방향마다 배율이 다른 배치는 오류를 낸다.
- `julia --project=. bin/nuri.jl faces 파일.step`이 면 번호를 보여 준다. 열전도 `[[boundary]]`와 구조 `[[fixed]]`, `[[load]]`에 `faces = [3, 5]`를 쓴다.
- 구조는 굽은 면에도 고정, 힘, 압력을 준다. 예: `examples/solid3d/pressure_tube.toml`.
- 열전도와 구조는 STEP·STL의 모서리를 정확히 자른다 (`packages/NuriGrid3D/src/cut_quadrature.jl`을 같이 쓴다). 예: `examples/heat3d/plate_hole_step.toml`.
- 구조는 최대 응력을 형상 표면에서도 재고, 그 자리를 결과에 적는다. 구멍 뚫린 판에서 CalculiX보다 3~8 % 크다 (요소 2~5 mm, 구멍 반지름 8 mm).
- 구조의 기본 풀이기는 `MultifrontalLDLT`다. 14만 자유도를 약 9초에 분해한다 (작업 116).
- 구조는 최대 응력 근처의 요소를 스스로 나누며 다시 푼다 (`[mesh] stress_refinement`). 요소 크기가 자동이면 켜진다. 예: `examples/solid3d/plate_hole_pull.toml`.
- 이론 응력이 무한대인 자리 (둥글기가 없는 오목한 모서리, 완전히 고정한 면)는 둘레를 빼고 나머지의 최대 응력을 찾는다. 결과에 두 값을 모두 적는다. 예: `examples/solid3d/stepped_plate_pull.toml`.
- 유동은 STEP 형상의 안쪽 흐름을 푼다 (관, 매니폴드). `[[port]]`에 면 번호와 속도, 유량, 압력을 쓰고, `[[wall]]`에 움직이는 벽을 쓴다. 예: `examples/flow3d/pipe_tee.toml`. 코드: `internal_flow.jl`, `internal_flow_case.jl`.
- 내부 유동의 포트 면은 비스듬해도 된다 (`internal_slanted_port.jl`). `[[port]]`의 `time_profile`로 속도나 압력을 시간에 따라 바꾼다 (`NuriCore`의 `time_signals.jl`, `internal_transient.jl`). `[[report.forces]]`로 벽이 받는 힘과 토크를 낸다 (`internal_wall_force.jl`). 예: `examples/flow3d/pulsating_pipe.toml`.
- 가는 관과 큰 통이 같이 있으면 내부 유동을 옥트리로 푼다 (`[grid] type = "octree"`, `cells_across`). 균일 격자의 칸이 300만 개를 넘으면 저절로 고른다. 예: `examples/flow3d/pipe_tank.toml`. 코드: `internal_octree_levels.jl` (칸 크기), `internal_octree_grid.jl` (면과 이웃), `internal_octree_flow.jl` (풀이). 정상 흐름이면 속도가 급히 휘는 칸을 스스로 더 나눠 다시 푼다 (`flow_refinement`, `internal_octree_refinement.jl`). 비스듬한 포트도 된다.
- 정상 내부 유동의 온도를 푼다 (작업 125). `[fluid]`에 `conductivity`, `specific_heat`, `[[port]]`에 `temperature`, `[[heat]]`에 벽의 조건 (온도, 열유속, 대류)을 쓴다. 예: `examples/flow3d/heated_pipe.toml`. 코드: `internal_heat.jl` (풀이), `internal_heat_case.jl` (케이스), `krylov.jl` (GMRES). 난류에서도 풀린다 (작업 137b). 예: `examples/flow3d/turbulent_heated_pipe.toml`.
- 내부 유동과 고체의 열전도를 이어 푼다 (작업 126, 솔버 `conjugate_heat3d`). `[flow]`는 `flow3d`, `[solid]`는 `heat3d_steady`와 같은 표다. 닿는 면은 저절로 찾는다. 예: `examples/coupling3d/cooling_plate.toml`. 코드: `packages/NuriCoupling3D`, `packages/NuriHeat3D/src/surface_exchange.jl`.
- 1D 회로와 3D 부품 하나를 이은 정상 상태를 푼다 (작업 128, 솔버 `circuit_part3d`). `[circuit]`은 `system`, `[part.flow]`는 `flow3d`, `[part.solid]`는 `heat3d_steady`와 같은 표다. 회로에서 3D로 풀 자리는 `type = "external_part_tl"`로 적는다. 예: `examples/coupling3d/cooling_circuit.toml`. 코드: `circuit_part.jl` (번갈아 풀기, 1D 정상 상태), `circuit_part_case.jl` (케이스), NuriNetwork의 `thermal_liquid_external_part.jl` (1D 부품).
- 1D 회로와 3D 부품을 시간에 따라 푼다 (작업 135). 같은 솔버 `circuit_part3d`에 `[time]` (`end_time`, `step`)을 쓰면 켜진다. 펌프 신호는 회로의 신호 블록으로, 열은 `time_profile`로 바꾼다. `[output] history`가 시각마다의 값을 CSV로 쓴다. 예: `examples/coupling3d/cooling_circuit_pulse.toml`. 코드: `circuit_part_transient.jl` (1D와 3D를 번갈아 전진), `transient_heat.jl` (유체와 고체의 온도), `packages/NuriFlow3D/src/internal_heat_transient.jl` (칸이 저장하는 열, 유량마다의 흐름), `packages/NuriSystem/src/system_stepper.jl` (1D를 조금씩 풀기).
- 까닭을 모르는 자리에서 응력이 계속 커지면 "최대 응력을 믿을 수 없음"이라고 경고한다.
- 재료가 10 %보다 적게 든 요소의 응력은 재료가 많은 이웃 요소에서 잰다 (`stress_source_elements`, 작업 103j). 둥글기의 얇은 끝에서 최대 응력이 튀던 문제를 고쳤다.
- 자동 좌굴 확인은 하중의 30배까지만 찾는다 (`BUCKLING_SEARCH_LIMIT`, 작업 103k). 그 안에 없으면 분해 한 번으로 끝난다. 기하 강성은 형상 안에서만 적분한다.
- 자동 나누기와 직접 풀이가 빨라졌다 (작업 103l). STEP·STL의 안팎은 가장 가까운 점의 법선으로 정하고 (`surface_signs.jl`), 소거 순서는 좁은 띠에서 찾는다. 속도는 `benchmarks/compare/speed_3d.jl plate_auto`로 잰다. 남은 시간은 잘린 요소의 적분점 (약 30 %)과 풀이 (약 35 %)다.
- 열전도의 자동 격자는 안쪽과 표면의 칸 크기가 같다 (작업 102b). 표면만 잘게 나누면 온도 오차가 거의 줄지 않는다. 속도는 `benchmarks/compare/speed_3d.jl heat heat_auto`로 잰다. 더 빠르게 하려면 2차 요소와 다중 격자 전처리가 다음 후보다 (보고서 102b).

다음 작업 (이 순서를 추천한다):

1. **1D-3D 잇기 넓히기.** 층류의 정상 상태 (작업 128)와 시간 변화 (작업 135)가 끝났다. 남은 후보:
   - 3D 부품 여러 개. 시작할 곳: `circuit_part_case.jl`이 `[part]` 하나만 받는다. `advance_circuit_part!`도 부품 하나를 가정한다.
   - 온도에 따라 변하는 3D 물성 (물의 점성은 20 °C에서 40 °C로 가면 약 35 % 작아진다).
   - 유체의 관성: 유량이 빨리 변할 때의 압력. 지금은 `result.flow_change_rate` 주의만 적는다.
   - 난류: 상태, 남은 불합격, 버린 시험, 다음 후보는 [turbulence.md](../turbulence.md)에 있다. 1D 회로와 이은 부품은 정상 상태에서만 난류를 푼다 (작업 137d). 회로가 시간에 따라 변하면 (`[time]`) 층류로만 푼다. 이으려면 유량마다 ν_t와 벽 막의 두께도 바꿔야 한다 (`with_flow`는 섞임을 그대로 둔다).
   - **벽 옆의 칸만 나누는 격자 (`[wall_refinement]`, 작업 260):** 매끈하게 굽은 벽에서 흐름이 떨어지는 자리에 쓴다. 균일 격자와 k-ε의 정상 흐름만 된다. 코드: `refined_levels.jl` (자료 구조), `refined_patches.jl` (자리 고르기), `refined_exchange.jl` (단계 사이의 값), `refined_momentum.jl` (단계 사이의 운동량), `refined_flow.jl` (풀이).
     다음 후보: (1) 관-통-관 (−9.5 %)의 통 옆벽을 나눠 본다. (2) 날개 (`airFoil2D`)의 저항 (−21 %)을 나눈 격자로 다시 잰다. (3) SST, 시간 변화, 고체와 잇기를 넣는다. (4) 굽은 벽을 찾아 저절로 나눈다. 지금은 사용자가 표를 적어야 한다.
     온도 (작업 261, `refined_heat.jl`)와 부력, 복사 (작업 262, `refined_buoyancy.jl`)도 풀린다. 모든 단계의 칸을 온도 식 하나에 모은다. 고체와 잇기는 아직 없다. 나눌 때 `layer_cells`는 기본값 4를 쓰고, 알고 싶은 벽은 끝까지 나눈다 (보고서 261의 "조심할 것").
   - 내부 유동의 부력에는 난류 에너지 식의 부력 항, 옥트리, 1D 회로, 고체와 잇기가 없다.
2. **제트의 남은 오차 줄이기.** 지름에 칸 12~16개이면 Re 100에서 −1 %, Re 300에서 −2 % 안팎이 남고, 칸을 줄여도 천천히 준다 (보고서 133). 벽 마찰은 고쳤으므로 다음 후보는 대류 식과 통 입구의 모서리다. 급하지 않다.

주의점:

- NuriGeometry, NuriHeat3D, NuriSolid3D, NuriFlow3D를 고친 뒤 처음 켤 때 20~80초가 든다. 번역한 코드를 저장하기 때문이다 (`precompile_workload.jl`, 작업 124). 코드를 자주 고칠 때는 `julia --pkgimages=no`로 켠다. 그러면 저장을 건너뛰어 5초쯤 든다.
- 내부 유동의 온도: 중심이 벽 속인 칸은 옆 칸에 합쳐 푼다 (`owners`). 따로 풀면 온도가 튄다. 온도는 들어오는 온도를 0으로 옮겨 푼다. 옮기지 않으면 온도가 고른 경우에 GMRES가 끝나지 않는다.
- `fit_weights`는 벽 힘과 벽 열유속이 같이 쓴다. 고치면 `bench_flow3d_internal.jl`과 `bench_flow3d_heat.jl` (약 2분 30초)을 모두 돌린다.
- 유체와 고체를 이을 때 열은 유체의 벽 조각에서 고체로 그대로 넣는다 (`SurfaceExchange`). 고체 쪽 적분점에서 열유속을 읽는 방식으로 바꾸면 두 격자의 넓이가 달라 열이 맞지 않는다.
- 1D-3D 잇기에서 회로에는 값과 기울기를 함께 준다 (`set_external_part!`). 값만 주면 여러 번 되풀이하거나 발산할 수 있다. 열이 회로에서 나갈 곳이 없으면 정상 상태가 없어 오류를 낸다.
- 회로의 `heat_slope`는 3D 열 풀이를 한 번 더 해서 구한다. 3D의 모든 경계가 열유속이면 기울기는 0이라 풀지 않는다 (`depends_on_inlet`).
- 벽 옆 면의 점성 항은 간격이 다른 세 점의 2계 미분이다 (`diffusion_scale`, 작업 133). 벽 쪽 항만 1/θ로 키우고 전체를 2/(θ₋+θ₊)로 키우지 않으면 마찰이 작아져 굵은 칸에서 압력 강하가 모자란다.
- 내부 유동의 오차는 이제 형상을 다각형으로 읽는 오차 (자동 설정에서 약 0.1 %)와 비슷하다. 수렴 차수를 잴 때는 `step_tolerance`를 줄이고, 지름의 칸 수를 홀수로 고른다 (축이 칸 가운데에 놓여 오차가 크다). 도는 벽이나 굽은 벽의 마찰이 틀리면 이론 속도를 넣고 읽어 봐서, 속도가 틀린지 읽는 식 (`fit_slope`)이 틀린지 먼저 나눈다 (작업 133).
- 내부 유동에서 한 면만 열린 칸은 막는다 (`close_dead_ends!`, 옥트리는 `dead_end_faces`). 벽이 격자 면에 접하는 자리에서 생기고, 그대로 두면 압력이 단계마다 커져 발산한다 (작업 128).
- 시간에 따라 풀 때 부품의 열은 3D만 저장한다. 1D 부품에는 부피의 1 %만 남긴다 (`CIRCUIT_VOLUME_SHARE`). 둘 다 저장하면 회로가 데워지는 빠르기가 틀린다.
- 3D 풀이는 관을 포트 바깥으로 몇 칸 잇는다. 그 칸이 열을 저장하면 부피가 20 %쯤 커진다. `heat_cell_volumes`가 뺀다.
- `SystemStepper`는 시각을 넘어서 사건 (꺾임)을 찾는다. 시각 0의 정상 상태는 신호를 시각 0에 멈춰서 구한다 (`frozen_time_s`).
- 1D 탱크의 입구로 열이 전도된다 (k A/D). 열을 버리지 않는 회로의 이론값과 비교할 때는 탱크의 넓이를 아주 작게 한다.
- 시간에 따라 푸는 온도의 격자 오차를 잴 때는 시간 간격을 충분히 줄인다. 벽 온도가 갑자기 바뀐 직후에는 시간 간격의 오차가 더 커서 차수가 틀리게 나온다.
- 번갈아 풀기만 하면 고체의 열저항이 클 때 발산할 수 있다. 그래서 GMRES로 푼다 (`solve_conjugate_heat`).
- NuriFlow3D나 NuriHeat3D를 고치면 NuriCoupling3D의 시험과 `benchmarks/bench_conjugate_heat3d.jl` (약 1분 45초), `benchmarks/bench_circuit_part3d.jl` (약 5분), `benchmarks/bench_circuit_transient3d.jl` (스레드 3개로 약 10분, 다른 계산과 함께이면 20분 넘게)도 돌린다. NuriSystem의 사건 풀이 (`simulate_events.jl`)를 고쳐도 마지막 것을 돌린다. NuriNetwork의 열액체를 고쳐도 NuriCoupling3D의 시험을 돌린다.
- 새 패키지를 만들면 루트 `Project.toml`을 고친 뒤 `Pkg.offline(true); Pkg.resolve()`로 `Manifest.toml`을 고친다.
- 함수를 담은 NamedTuple을 여러 단계로 넘기지 않는다. Julia가 번역하는 데 20초 넘게 쓴 적이 있다. 구조체와 보통 함수를 쓴다 (`UniformLookup`, `LevelLookup`).
- CAD에서 형상을 고쳐 다시 내보내면 면 번호가 바뀔 수 있다. 파일에 면 이름이 있으면 `faces = ["이름"]`을 쓴다.
- 구조의 형상 밖 가중치 α 기본값은 10⁻⁴이다 (작업 111). 10⁻⁶으로 되돌리면 굽은 면 압력에서 큰 변형 자동 판단이 잘못 켜진다.
- STEP 경로는 `nuri.jl`을 실행한 폴더 기준이다 (케이스 파일 기준이 아니다).
- 구조 defeaturing은 STEP 파일을 여러 번 다시 읽는다. 결과를 저장해 두지 않는다. 큰 파일이면 느리다.
- 시험 파일을 다시 만드는 명령은 `benchmarks/opencascade/step_reference.py` 첫머리에 있다. `cadquery-ocp`는 7.9.3.1.1을 쓴다 (8.0은 `TColgp`가 없다).
- OpenCASCADE 값도 틀릴 때가 있다 (타원 기둥 넓이, 한 공개 파일의 부피). 다르면 해석해나 다른 CAD로 내보낸 같은 부품과 비교한다.
- 잘린 요소의 적분은 두 깊이를 섞는다 (`add_shape_part!`). 두 부피가 1 %보다 많이 다르면 섞으면 안 된다. 부피가 음수가 되어 특징 영향 추정이 틀린다.
- CalculiX 구조 기준값을 다시 만드는 방법은 `benchmarks/calculix/solid3d_plate_hole/README.md`에 있다.
- 시험을 여러 개 같이 돌릴 때 Julia를 4개 넘게 켜지 않는다. 메모리 15 GB에서 하나가 죽은 적이 있다.
- 섞인 격자에서 요소 크기는 `mesh.element_size_m`이 아니라 `element_size(mesh, element)`다. 강성을 분해할 때는 `factorize_stiffness`가 아니라 `factorize_system`을 쓴다.
- 요소가 STEP 다각형의 변보다 작아지면 꼭짓점의 가짜 응력을 본다. 요소를 나눌 때는 STEP 허용 오차 비율 1e-5를 쓴다 (`REFINED_STEP_TOLERANCE_RATIO`).
- 최대 응력에서 뺀 자리는 `StressExclusion`이다. 자리를 빼면 처음 격자에서 다시 나눈다. 그대로 이어서 나누면 뺀 자리의 작은 요소 때문에 자유도 한도에 걸린다.
- 법선 방향만 잡은 고정 면 (대칭면)은 빼면 안 된다. 진짜 최대 응력이 그 가장자리에 있을 수 있다 (`restrains_tangent`).
- Gmsh로 STEP을 만들 때 좌표를 mm로 쓴다. Gmsh는 단위를 mm로 적는다. `Dilate`로 키우면 모든 면이 스플라인이 되므로 좌표에 배율을 곱한다.
- 내부 유동의 압력 포트는 격자 끝이 아니라 포트 면의 평균 압력을 맞춘다 (`match_port_pressures!`). 격자 끝에 바로 주면 유량 배분이 틀린다.
- 내부 유동에서 벽까지의 거리에 하한을 크게 두지 않는다 (`cut_faces`). 마찰이 작아져서 칸을 줄여도 압력 강하 오차가 남는다.
- 내부 유동의 유량은 면의 열린 부분에서 평균한 속도로 센다 (`face_flux!`). 벽 속 면에는 벽의 속도를 넣어 둔다 (`fill_wall_velocity!`). 옥트리에도 둘 다 있다. 빼면 도는 원통의 토크가 3~6 % 작아진다 (작업 119).
- 도는 벽의 마찰은 벽과 함께 도는 강체의 속도를 뺀 뒤 기울기를 구한다 (`wall_patch`). 안 빼면 안쪽 원통의 토크가 37 % 작다.
- 벽 힘의 최소 제곱에서 `CUBIC_PENALTY`를 줄이면 정상 흐름의 마찰력이 커지고, 키우면 맥동 흐름의 마찰력이 늦어진다. 고치면 I1, I4, I5를 모두 다시 돌린다.
- 내부 유동의 옥트리에서 크기가 다른 칸의 값은 `InterpolatedValue`로 읽는다. 압력 풀이는 간단한 두 점 기울기를 쓰고, 운동량은 보간한 압력을 쓴다. 정상 해에서는 압력 보정이 0이라 두 점 기울기의 오차가 남지 않는다. 식을 고치면 "모든 칸이 같은 크기이면 균일 격자와 같다" 시험을 먼저 돌린다.
- 옥트리의 칸을 손으로 만들 때는 포트 둘레의 칸을 모두 같은 크기로 둔다. 다르면 오류를 낸다.
- 내부 유동의 제트 (Re 100 이상)는 폭에 칸 12개 이상을 쓴다. 8개이면 Re 300의 압력 강하가 3.6 % 작다 (작업 133). 식을 고치면 `bench_flow3d_internal.jl`의 I7, I9에 적어 둔 균일 격자 값도 다시 구한다. 풀이 식을 고치면 `benchmarks/long_flow3d_pipe_tank.jl`도 돌린다 (약 20분).
- 벽 힘을 압력 강하 × 넓이와 비교할 때는 두 포트의 속도 분포가 같은지 본다. 다르면 포트의 운동량을 넣는다.
- 옥트리의 벽 힘은 조각마다 점이 넉넉한 크기의 칸을 고른다 (`best_fit`). 조각과 같은 크기의 칸만 쓰면 칸 크기가 바뀌는 자리에서 압력을 작게 읽는다 (작업 122).
- 내부 유동 벤치마크 (`bench_flow3d_internal.jl`)는 스레드 1개로 약 4~5분이다.
- 내부 유동의 정상 풀이는 중간 상태가 실제 시간의 흐름이 아니다 (`steady_acceleration.jl`). 과도 응답이 필요하면 `run_internal_transient!`을 쓰거나 `accelerate=false, cfl=0.5`로 부른다.
- **OpenFOAM 기준값은 Ubuntu 24.04의 `openfoam` 1912 (apt)로 만든다** (`WM_PROJECT_DIR=/usr/share/openfoam`, `controlDict`에 `functions`를 쓰면 멈춘다). conda-forge의 2412는 simpleFoam, pisoFoam, interFoam의 점성 힘이 틀리다. 층류 관의 압력 기울기가 이론의 1.252배였고, Ubuntu 1912와 conda icoFoam은 1.004배다. 새 설치본은 먼저 층류 관으로 확인한다 (`turbulent_pipe_tank.py <폴더> 100 1 pipe`). 앞 작업의 기준값 가운데 구 Re 100 (1.1023 → 1.1003)과 물기둥 붕괴 (0.3 %)는 다시 풀어 판정이 그대로다 (보고서 137).
- 내부 유동의 난류 (작업 137): 벽에 잘린 면의 열린 넓이 (`measure_cut_faces!`)와 유량을 넓이에 맞게 나누는 식 (`flux_shares`)이 정확도의 열쇠다. 이 식들이나 `mix_pockets!`, `wall_balance`를 고치면 `long_flow3d_turbulence.jl`의 비스듬한 관 16칸을 끝까지 푼다 (약 15분). 10칸에서 맞던 식이 16칸에서 발산한 적이 있다.
- 난류의 OpenFOAM 기준값을 만들면 **난류가 살아 있는지 먼저 본다** (k의 크기, 관 마찰 식). `TJunction`의 처음 ε은 난류를 없애고, 칸이 가늘면 다시 살아나지 않는다. 관 마찰이 절반까지 줄어도 풀이는 조용히 끝난다 (작업 137c).
- 앞끝이 칸보다 가는 몸 (날개)의 힘은 벽에서 재지 않는다. `[[report.forces]]`에 `box_lower`, `box_upper`를 적어 운동량으로 잰다. 벽에서 재면 저항이 2배로 나온다 (작업 195i).
- **날개 (`airFoil2D`)의 남은 차이:** 합격이지만 저항이 21 % 작고 양력이 4.5 % 크다. 다음에 볼 것: 칸 128개 (작업 195j).
- **QUICK과 얇은 층:** 칸 두세 개보다 얇은 느린 층의 옆에서 QUICK은 전체 압력을 유입보다 10~15 % 키운다. 난류의 자동 선택은 아직 QUICK이다. `bounded_quick`으로 다른 난류 벤치마크를 다시 풀어 보고, 모두 나아지면 난류의 자동 선택으로 바꾼다.
- 정상 난류를 가는 칸으로 풀 때는 거친 칸의 답에서 시작한다 (`start_from!`). 케이스 파일의 키로 만드는 것이 다음 후보다. 2D 흐름은 형상의 두께가 칸 크기와 같아야 하므로 거친 형상을 따로 만들어야 한다 (작업 195i).
- OpenFOAM의 정상 풀이는 잔차가 작아도 덜 풀린 때가 있다. 비교할 값이 멈췄는지 보고, 거친 칸의 답 (`mapFields`)에서도 시작해 두 풀이가 만나는지 본다. 혼합기의 토크는 10,500번 뒤에도 18 % 컸다 (작업 195i).
- 도는 영역에는 표준 k-ε을 쓴다. Realizable k-ε은 회전 좌표에서 난류 점성이 너무 작다 (작업 195i).
- `advance_wall_energy!`를 고치면 `long_openfoam_turbulent.jl pitz cavity`와 `long_flow3d_turbulence.jl tank`를 돌린다. 흐름이 벽에서 떨어지는 문제가 이 식에 가장 민감하다.
- 자유도 10만이 넘는 구조 해석을 넷 이상 같이 돌리지 않는다. 메모리 (하나에 약 3 GB)가 모자랄 수 있다.
- 구조와 유동은 스레드를 쓴다. `julia -t auto --project=. bin/nuri.jl run 케이스`로 켠다. 안 켜면 답은 같고 더 느리다.
- 구조의 `StressExclusion`은 안에 사전을 고쳐 쓰므로 여러 스레드에서 함께 부르면 안 된다. 거리 계산 (`signed_distance`)은 함께 불러도 된다.
- 희소 행렬 덧셈 (`A + B`)은 값이 0인 자리를 지운다. 강성 행렬에 쓰면 한 절점의 세 성분이 다른 자리를 갖게 되어 분해가 느려진다 (`column_groups`).
