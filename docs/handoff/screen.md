# 화면 이어서 하기

해석 화면과 1D 블록 화면을 다룬다. 쓰는 법은 [screen.md](../screen.md)에 있다.
[인수인계 첫 문서](../handoff.md)에서 나눈 문서다 (2026-12-26). 경로는 저장소 폴더를 기준으로 적었다.

## 화면 배치와 1D 키보드 조작 (2026-12-27)

- [사용법](../screen.md#화면-바꾸기)과 [검증 기록](../reports/160-desktop-layout-and-diagram.md). 브라우저 쪽만 고쳤다. 서버, 저장 형식, 해석기의 식은 그대로다.
- 좁은 창에 맞춘 크기를 저장값에 덮어쓰지 않는다. 3D에서 사용자가 확대했다면 창을 조절해도 그 배율을 지킨다. 처음 화면 맞춤과 구분한다.
- 1D 회로에서 블록을 누른 뒤 R을 두 번 눌렀을 때 180도가 되어야 한다. Chromium에서 누르는 순간 그림이 바뀌면 키보드 초점이 빠졌다. `diagram_check.js`가 실제 초점과 각도를 모두 본다.
- 다음에는 처음 쓰는 사람이 글과 그림만 보고 해석을 고르고 패널을 복구할 수 있는지 관찰한다. 자동화 시험은 사람의 이해도를 측정하지 못한다.

## 해석 화면 이어서 하기 (작업 241 다음, 2026-12-24)

먼저 읽을 것: `docs/screen.md` (쓰는 법, 구조), `docs/reports/160-analysis-screen-3d-view.md`, `docs/reports/161-analysis-screen-conditions.md`, `docs/reports/162-analysis-screen-results.md`, `docs/reports/163-analysis-screen-heat.md`, `docs/reports/164-analysis-screen-vibration.md`, `docs/reports/165-analysis-screen-flow.md`, `docs/reports/166-restore-removed-features.md`, `docs/reports/167-model-to-analysis.md`, `docs/reports/168-inner-space.md`, `docs/reports/169-point-values.md`, `docs/reports/178-old-shapes.md`, `docs/reports/179-inner-values.md`, `docs/reports/181-heat-over-time.md`, `docs/reports/183-shaking-screen.md`, `docs/reports/184-changing-heat.md`, `docs/reports/188-shaking-stress-refinement.md`, `docs/reports/189-shaking-fatigue.md`, `docs/reports/192-changing-flow.md`, `docs/reports/193-fatigue-with-steady-load.md`, `docs/reports/194-combined-stress-colors.md`, `docs/reports/195-shaken-assemblies.md`, `docs/reports/198-assembly-stress-refinement.md`, `docs/reports/199-assembly-load-stress.md`. 설계 문서: <https://claude.ai/artifact/1fy8m1cZxJMh3FWZUZkCLx>. 사용자가 2026-12-23에 만들기를 승인했다. 사용자는 시안의 모양이 마음에 들지 않지만 써 보고 고치겠다고 했고, 화면을 자유롭게 바꿀 수 있어야 한다고 했다.

지금 되는 것: 형상을 열어 구조 해석 케이스를 만들고, 재질, 고정, 하중, 자동 설정을 화면에서 정하고 (작업 161), 풀고, 판정과 응력과 변위를 본다 (작업 162). 구조 해석, 정상 열전도 (작업 163), 고유 진동 (작업 164), 관 속 흐름 (작업 165)을 화면만으로 끝낸다. 구조 해석과 열전도에서 작은 특징을 지우고 풀고, 지운 것을 하나씩 되살린다 (작업 166). CAD 모델에서 바로 해석을 만들고, 치수를 고친 뒤 같은 해석을 다시 푼다 (작업 167). 관의 쇠 형상에서 유체가 채우는 속 공간을 뽑아 흐름을 푼다 (작업 168). 3D 결과를 누르면 그 자리의 값이 숫자로 나온다 (작업 169). 형상이 CAD 모델보다 오래되면 알리고 다시 만든다 (작업 178). 구조와 열전도의 부품을 잘라 안쪽의 응력, 변위, 온도를 본다 (작업 179). 데우거나 식힐 때 시간마다의 온도를 막대와 그래프로 본다 (작업 181). 부품을 흔들 때 진동수마다의 변위와 응력을 본다 (작업 183). 온도와 열을 시간의 표로 바꾼다 (작업 184). 관 속 흐름의 유량, 속도, 압력도 시간의 표로 바꾸고, 시각마다의 압력 강하와 3D 그림을 본다 (작업 192).

흔들리는 조립품도 부품마다 판정하고 3D로 본다 (작업 195). 붙인 조립품은 최대 응력 근처의 요소를 저절로 나눈다 (작업 198, `refine_part_vibrations`). 떨어질 수 있는 접촉은 나눌 때마다 접촉을 다시 풀어야 해서 저절로 나누지 않는다.

일정한 하중과 볼트가 만든 응력도 조립품의 강성에 넣는다 (작업 199, `with_load_stress`). 마찰 없는 접촉에서는 넣지 못한다. 접촉면이 돌 때 압력의 방향이 도는 항이 없기 때문이다. 응력이 넓게 퍼진 큰 부품은 나누지 않는다 (`is_broadly_stressed`).

조립품의 고유 진동도 화면에서 푼다 (작업 221, `contactVibration`, `mode_part_view`). 비교 기준은 `benchmarks/calculix/solid3d_lap_joint/`다.

재질이 다른 부품의 열전도와 열응력도 화면에서 푼다 (작업 224, 보고서 `docs/reports/224-heat-assembly-screen.md`). 조립품의 STEP을 부품으로 나누는 코드는 `NuriGeometry`의 `step/assembly.jl` 한 곳이다. 열전도, 접촉이 함께 쓴다. 예: `examples/heat3d/two_layer_strip.toml`, `examples/solid3d/two_layer_strip_heat.toml`. 비교 기준은 `benchmarks/calculix/solid3d_heated_strip/`다.

금속의 영구 변형도 화면에서 푼다 (작업 225, `web/yielding.js`, `judge_yielding`, 보고서 `docs/reports/225-yielding-screen.md`). 탄성 응력으로 요소를 나눈 뒤, 마지막보다 2단계 성긴 격자부터 소성을 푼다. 두 격자의 변위와 영구 변형률이 5% 안으로 같으면 멈춘다 (`solve_plastic_levels`). 그래서 `solution`의 격자가 `linear_solution`의 것보다 성길 수 있다.

부품 하나의 불규칙한 진동과 피로도 화면에서 푼다 (작업 230, 보고서 `docs/reports/230-random-vibration.md`). 풀이는 `random_vibration.jl` (응답의 1σ), `random_cycles.jl` (Dirlik의 되풀이 분포), `random_stress_check.jl` (최대 자리와 요소 나누기)이고, 판정은 `NuriOperations`의 `random_shaking.jl`이다. 비교 기준은 `benchmarks/calculix/solid3d_random/`과 NAFEMS 시험 5R이다.

조립품의 불규칙한 진동도 부품마다 판정한다 (작업 239, 보고서 `docs/reports/239-random-assembly.md`). `RandomResponse`가 부품 하나와 조립품을 함께 나타내고, `part_response`가 부품 하나의 몫을 꺼낸다. 부품마다의 응력과 요소 나누기는 흔들기와 같은 코드 (`assembly_vibration_stress.jl`)다. 이음이 버티는지는 `random_joints.jl`이 본다. 비교 기준은 `benchmarks/calculix/solid3d_random_joined/`다. 고른 격자 두 개의 응력이 같은 부품도 한 번은 나눠서 확인한다 (작업 240, `PartRefinement`의 `is_even_settled`).

접촉이 있는 조립품의 영구 변형도 화면에서 푼다 (작업 241, 보고서 `docs/reports/241-plastic-contact.md`). 풀이는 `NuriSolid3D`의 `plastic_contact.jl` (`solve_plastic_contact`)이다. 먼저 볼트를 조이고 부품을 끼우고 (`seating`), 그다음 하중을 준다. 걸음마다 바깥 뉴턴 반복이 소성을 선형으로 바꾸고, 안쪽에서 `solve_load_step!`이 접촉을 정확히 푼다. 판정은 `judge_yielding_contact`다. 비교 기준은 `benchmarks/calculix/solid3d_bolt/`의 항복하는 볼트다.

다음 후보 (순서는 추천이다):

1. 마찰 없는 접촉에서도 일정한 하중의 응력을 강성에 넣기. 압력이 면을 따라 도는 항이 필요하다. 시작할 곳: `with_load_stress`, `geometric_stiffness`.
2. 떨어질 수 있는 접촉이 있는 조립품에서 최대 응력 근처의 요소를 저절로 나누기.
3. 재질이 다른 부품을 평평하게 이은 모서리의 응력. 요소를 줄일수록 천천히 커지는데, 지금은 오목한 이음 끝만 최대 응력에서 뺀다.
4. 접촉이 있는 소성을 빠르게 풀기. 자유도 24,000개, 마찰과 볼트가 있으면 약 4분이다 (탄성의 5배). 시간의 대부분은 접촉을 반복할 때마다 행렬을 다시 분해하는 것이다. 시작할 곳: `plastic_contact_step`.
5. 정한 점 (`[[point]]`)을 화면에서 더하고 지우기. 지금은 케이스 파일과 조작에서만 정한다. 결과의 표에는 나온다 (작업 242, `point_quantities`).

주의:

- 3D에 쓰는 배열의 목록은 `Pair{String, Any}[]`로 만든다. 값의 형을 `Vector{Float32}`로 정하면 삼각형의 번호까지 실수로 저장되어 부품이 보이지 않는다 (작업 230). 새 3D 결과의 화면 시험은 색이 칠해진 넓이를 잰다 (`random_check.js`의 `coloredShare`).
- 부품이 여럿인 형상의 해석은 `web/analyses.js`의 `ASSEMBLY_ANALYSES`에 있다. 솔버의 이름이 같아도 (`solid3d_harmonic`) 조건 패널이 다르다.
- 새 해석은 `web/analyses.js`의 `ANALYSES`에 한 줄과 조건 파일 하나를 더한다. 본보기는 `web/heat_conditions.js`와 `web/flow_conditions.js`다. 풀기 전에 아는 값은 `setting_ops.jl`의 `known_before_run`에, 3D 색은 `surface_field.jl`의 `write_result_view`, `panels/results.js`의 `FIELDS_OF`, `result_view.js`의 `FIELDS`에, 판정은 `judgement.jl`의 `result_checks`와 `judge`에 더한다.
- 시간에 따라 변하는 값은 `이름_times` 배열에 시각마다의 값을 차례로 잇고 `write_surface(…; times_s=…)`에 시각을 준다. `이름` 배열은 끝 시각의 값이다. `result_probe`는 이 배열이 있으면 `history`를 준다.
- 시간에 따라 변하는 흐름은 `time.initial`이 시작 상태를 정한다 (`steady`: 시각 0의 값으로 푼 정상 흐름, `rest`: 멈춘 유체). 정상 흐름을 풀 때 `with_time_factor`로 포트를 시각 0에 멈춰 둔다. 기록은 `InternalFlowRecorder`의 `frames`에 있고, `show_frame!`이 그 시각의 상태를 풀이에 되돌려 놓는다. 보고서 192. 층류에서 유량이 변하면 들어오는 속도의 모양은 `ChangingProfile` (`internal_inflow_profile.jl`)이 흐름과 함께 푼다. `profile = "steady_developed"`는 모양을 포물선에 붙든다. 난류와 비스듬한 포트에서는 아직 모양이 변하지 않는다. 보고서 192b.
- 표를 쓰는 조건은 `web/changing_value.js`의 `changingValue`를 쓴다. 갑자기 바뀌는 표를 받지 않으면 `canJump: false`를 준다.
- 풀이가 있는 화면 시험은 다른 계산과 함께 돌리지 않는다. CPU 4개에서 OpenFOAM 하나와 함께 돌리면 2분 걸리던 `flow_check.js`가 7분을 넘겼다.
- 시간의 표와 사인파는 `NuriCore`의 `time_signals.jl`이 읽는다. 열전도, 유동, 1D-3D 잇기가 함께 쓴다. 케이스 키의 틀은 `schema_shared.jl`의 `time_profile_key`다. 열전도의 조건은 `TimedValue`로 두고, 하중은 `load_in_time`이 조건마다 한 번만 조립한다.
- 흔들기 해석은 고른 격자에서 진동 모양을 찾은 뒤, 최대 응력 근처의 요소를 나눈 격자에서는 그 모양을 고쳐 쓴다 (`modal.jl`의 `refined_modes`). 처음부터 다시 찾는 것보다 약 3배 빠르고 답은 같다. 요소 나누기는 정적 해석과 같은 `solve_stress_refined`다.
- 입력 칸의 처음 글은 `make`가 `defaultValue`에도 넣는다. `refill`이 그것으로 고친 칸인지 알고, 고른 글자도 지킨다. 패널을 다시 그릴 때 `replaceChildren`을 바로 쓰면 고른 칸이 풀린다. `refill`을 쓴다.
- 그래프의 가로 축은 시간이 기본이다. 다른 값이면 `new TimeCurves({ name, unit })`으로 준다.
- 흔들리는 응답의 3D 값에는 `frequency_Hz`가 있다. 응력과 변위의 진동수가 다르면 응력을 볼 때의 움직임은 `<응력의 이름>_motion`이다 (`von_mises_motion`, `combined_von_mises_motion`).
- 코드를 고친 뒤 처음 켤 때는 패키지를 다시 컴파일한다. 1D 블록이 바뀌면 `NuriDiagram`이 블록 목록을 새로 만들어 가장 오래 걸린다 (약 80초). 만들 때 계산이 많은 부품은 `block_catalog.jl`의 `HEAVY_COMPONENTS`에 넣는다. 2026-12-24에 2상 열교환기 4개가 빠져 있어 5분 20초가 걸렸다. 부품 하나에 10초가 넘으면 경고가 나온다.
- 형상 안쪽의 값은 `write_surface(…; volume=…)`로 고른 간격의 표본을 쓴다. 고체는 `inner_samples(형상, 점마다의 값, 값의 수)`가 표본을 만든다. 이름은 `_inside`로 끝내고 `result_probe.jl`의 `INNER_FIELDS`와 `result_view.js`의 `SECTION_FIELDS`에 더한다. 화면은 `web/section.js`가 잘라서 그린다. 벽 바깥 점의 값은 벽에서 맞는 값이 나오게 정한다 (`internal_sampling.jl`의 `outside_values`). 0으로 두면 벽 옆의 색이 틀린다.
- `flow3d`는 갈래가 셋이다. 화면은 `case_check`의 `variant`가 `internal`일 때만 고친다 (`conditions.js`의 `isInternalFlow`).
- 새 패널은 `web/panels/<이름>.js` 하나와 `web/look/layout.json`의 한 줄이다. 색은 `web/look/theme.css`의 변수만 쓴다. 3D의 색도 같은 변수에서 읽는다.
- 화면에서만 되는 일을 만들지 않는다. 모든 일은 등록된 조작으로 한다. 그래야 에이전트도 같은 일을 한다.
- 화면을 고치면 `node packages/NuriScreen/test/browser/screen_check.js`를 돌린다. Playwright가 필요하고 약 30초 걸린다. 조건은 `conditions_check.js`, 풀이와 결과는 `results_check.js` (1~2분), 열전도는 `heat_check.js` (1~2분), 진동은 `vibration_check.js` (1~2분), 흔들기는 `shake_check.js` (약 6분), 시간의 표는 `heat_change_check.js` (1~2분), 관 속 흐름은 `flow_check.js` (2~3분), 시간에 따라 변하는 흐름은 `flow_time_check.js` (2~3분), 작은 특징은 `features_check.js` (1~2분), CAD 모델에서 해석 만들기는 `model_analysis_check.js` (1~2분), 속 공간 뽑기는 `inner_space_check.js` (약 1분)가 본다. 시험이 통과해도 사진 (`node … <폴더>`)을 눈으로 본다. 작업 163에서 숫자는 맞고 3D만 비어 있던 적이 있다. Julia 시험에는 들어 있지 않다.
- 3D의 보는 방향은 `view3d.js`의 `axesNow` (화면의 오른쪽, 위, 사용자 쪽 벡터)다. 가로 각과 세로 각으로 되돌리지 않는다. 그러면 위아래에서 막힌다 (2026-12-23 사용자가 회전이 막힌다고 해서 고쳤다). 사용자는 Firefox를 쓴다. 클라우드에서 Firefox로 시험하려면 conda-forge의 `firefox`, `geckodriver`와 apt의 `libegl1`, `libgl1-mesa-dri`, `xvfb`를 설치한다.
- 답이 늦게 오는 일은 `app.target` (지금 여는 파일)과 비교하고 다르면 버린다. 지금 값에서 새 값을 만드는 고치기는 `app.case.edit`에 함수로 준다.
- 결과가 지금 케이스의 것인지는 `runs.jl`의 `solved_content` (이름과 판정 기준을 뺀 케이스와 형상 파일의 지문)로 안다. 풀이에 쓰지 않는 키를 더하면 여기에서도 뺀다.
- 작은 특징의 관심 값과 되살린 자리는 상자의 자리 (m)로 적는다. CAD 치수를 고치면 상자는 따라 옮겨지지 않는다. 면 이름으로 적게 바꾸면 좋다.
- 작은 특징을 지우는 코드 (`NuriGeometry`의 `features.jl`)를 고치면 `benchmarks/bench_solid3d_defeaturing.jl`과 `bench_heat3d_defeaturing.jl`을 꼭 돌린다 (각 약 2분). 작업 166에서 구멍을 메울 자리를 모서리까지 넓혔더니 함정 하나를 놓쳤다. 특징의 상자를 넓히는 것도 추정값을 바꾼다.
- 기본 도형 (상자, 원기둥)만 있는 케이스는 아직 그리지 못한다. 면 번호가 없기 때문이다.
- 조작은 `:default` 스레드에서 돈다. 스레드가 하나면 오래 걸리는 조작이 다른 조작을 막는다. 45초 안에 끝내지 못하는 일은 따로 켠 프로세스로 돌린다.

## 1D 블록 화면 이어서 하기 (작업 170 다음, 2026-12-23)

먼저 읽을 것: `docs/screen.md` "1D 회로 만들기", `docs/tasks/170-diagram-screen.md` (조작과 화면의 약속), `docs/reports/170-diagram-screen.md`.

지금 되는 것: 빈 그림에서 회로를 만들어 풀고 그래프를 본다. 등록된 블록 696개가 모두 목록에 있다. 에이전트는 `diagram_edit`으로 같은 파일을 고친다.

1. **센서 없이 값 보기.** 선을 누르면 그 절점의 전압, 압력, 온도를 그래프로 보인다. 풀이가 절점의 값을 결과에 적어야 한다.
2. **많이 쓰는 블록의 이름과 값.** 값의 키 (`c`, `r`, `g`)만 보이는 블록에 한국어 이름을 더한다. 목록의 `values`에 `text`를 채우면 화면에 나온다.
3. **묶기 (subsystem)와 선까지 복사.** Ctrl+D는 블록만 복사한다.
4. **접지가 없는 회로를 풀기 전에 알리기.** 지금은 풀 때 특이 행렬로 멈춘다.

주의:

- 블록의 크기와 단자의 자리는 두 곳에 있다: `web/diagram_shape.js`와 `diagram_layout.jl`의 `block_height`. 함께 고친다.
- 1D 블록을 등록하거나 키를 더하면 `packages/NuriDiagram/test/runtests.jl` (약 3분)을 돌린다. 꼭 적는 값이 있는 블록은 `block_values.jl`의 `INITIAL_VALUES`에 처음 값을 적는다. 2026-12-24에 이 값이 빠진 `hydraulic_fluid_sh`가 병합되어 화면이 켜지지 않았다. 이제는 그 블록만 목록에서 빠지고 경고가 나온다.
- 새 1D 블록을 등록하면 목록에 저절로 나온다. 묶음, 이름, 기호가 어색하면 `packages/NuriDiagram/src/`의 목록 파일과 `web/diagram_symbols.js`를 고친다. 시험이 포트의 수를 견준다.
- 지금 값에서 새 값을 만드는 고치기 (돌리기, 옮기기)는 `app.diagram.edit`에 함수로 준다. 목록으로 주면 빨리 두 번 눌렀을 때 한 번만 된다.
- 브라우저의 끌어 놓기 (HTML5 drag)를 쓰지 않는다. 자동 시험의 Firefox에서 되지 않았다. 포인터 사건으로 끈다.
- 화면을 고치면 `node packages/NuriScreen/test/browser/diagram_check.js <폴더>`를 돌리고 사진을 본다.
- 목록을 만들다 찾은 풀이 쪽 문제 둘 (고치지 않음): `fluids_pipe_il`의 `elevation_input`과 `gravity_input`은 케이스에서 쓸 수 없다 (`case_registry_fluid_systems.jl`이 기호로 읽는데 생성자는 Bool을 받는다). `n_channel_jfet`과 `p_channel_jfet`은 `Idss_point`나 `small_signal_point`를 혼자 적으면 받지 않는다.
