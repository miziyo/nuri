# 구조 이어서 하기

구조 해석과 구조 기본 예제를 다룬다.
[인수인계 첫 문서](../handoff.md)에서 나눈 문서다 (2026-12-26). 경로는 저장소 폴더를 기준으로 적었다.

## 서로 다른 격자의 평면 접촉 (2026-12-27)

[103d 후속 검증](../reports/103d-box-contact-integration.md)에서 상자끼리 맞닿은 평면의 적분점 누락과 중복을 보완했다. 원점 이동 48건과 모서리 3건도 통과했다. 아래의 요소 자동 분할은 여전히 남아 있다. 이 검증은 일반 곡면과 긴 구조 예제 전체를 보장하지 않는다.

## 구조 이어서 하기 (작업 103l 다음, 2026-12-23)

먼저 읽을 것: `docs/reports/103i-solid3d-loaded-harmonic.md`, `docs/reports/103h-solid3d-bolt-preload.md`, `docs/reports/103g-solid3d-assembly-vibration.md`, `docs/reports/103f-solid3d-friction.md`, `docs/reports/103e-solid3d-harmonic.md`, `docs/reports/103d-solid3d-contact.md`, `docs/reports/103c-solid3d-modal.md`, `docs/reports/116-solid-solve-cost.md`.

지금 되는 것:

- 케이스 솔버 `solid3d_modal`이 고유 진동수, 방향마다 유효 질량 비율, 모드 모양 (VTK)을 낸다. 예: `examples/solid3d/plate_hole_vibration.toml`.
- 하중이 있으면 하중을 받은 상태의 진동수를 구한다 (`[analysis] load_stress`). 고정이 없으면 강체 모드를 따로 센다.
- 요소 크기를 1.5배로 한 해와 비교해 진동수의 오차를 어림하고, 크면 요소를 줄인다.
- 도는 물체의 진동수도 구한다 (`[body] rotation_speed`, 부품 하나만).
- 진동 코드: `modal.jl` (질량, 풀이), `rotating_modes.jl` (도는 물체), `eigen_solver.jl` (고윳값), `modal_case.jl` (케이스).
- 케이스 솔버 `solid3d_harmonic`이 흔들리는 하중이나 바닥 진동의 변위와 응력을 진동수마다 낸다. 예: `examples/solid3d/plate_hole_shake.toml`. 코드: `harmonic.jl` (모드를 더함), `harmonic_case.jl` (케이스).
- 요소 크기 자동 확인은 진동, 응답, 접촉 케이스가 함께 쓴다 (`size_check.jl`의 `solve_with_size_check`).
- 케이스 솔버 `solid3d_contact`가 여러 부품의 접촉 (떨어질 수 있음)과 붙임을 푼다. STEP 조립품의 입체마다 부품 하나를 만든다. 예: `examples/solid3d/press_fit.toml`.
- 접촉에 쿨롱 마찰을 넣을 수 있다 (`type = "friction"`, `friction_coefficient`). 미끄러지는 넓이와 길이를 내고, 마찰이 버티지 못하면 경고한다. 예: `examples/solid3d/press_fit_push.toml`.
- `solid3d_modal`과 `solid3d_harmonic`이 조립품을 푼다 (`[[part]]`, `[[contact]]`, `[[bolt]]`가 있거나 STEP에 입체가 여럿이면). 코드: `assembly.jl`의 `SolidAssembly`. 부품 하나와 조립품을 같은 함수 (`system_problems`, `free_stiffness`, `assemble_mass`)로 다룬다. 예: `examples/solid3d/press_fit_vibration.toml`.
- 볼트를 정한 힘으로 조인 뒤 하중을 준다 (`[[bolt]]`). 하중을 차례로 바꿀 수 있고 (`[analysis] load_factors`), 되돌리면 마찰력이 남는다. 코드: `bolt.jl` (축과 자를 자리), `contact.jl`의 `solve_contact_history`. 예: `examples/solid3d/bolted_plates.toml`.
- `solid3d_harmonic`에서 `[[load]]`나 `[body]`에 `steady = true`를 적으면 일정한 하중이다. 그 하중을 받은 상태에서 흔들고, 흔들리는 몫을 낸다. 두 하중의 응력을 합친 값은 `stress_check.combined`에 있다 (작업 193, `combined_stress.jl`). 예: `examples/solid3d/plate_hole_pushed_shake.toml`.
- `solid3d_harmonic`이 볼트로 조이거나 눌러 이은 조립품을 흔든다. 흔들림이 이음을 떼거나 미끄러뜨릴 만큼 크면 경고한다 (`overloaded_contact_share`). 부품마다의 최대 응력은 `parts` (`PartVibration`)에 있다 (작업 195). 예: `examples/solid3d/bolted_plates_shake.toml`.
- 적지 않은 맞닿은 쌍은 자동으로 붙이고 알린다. 부품이 빠져나가면 경고한다.
- 접촉 코드: `contact.jl` (찾기, 풀이), `contact_case.jl` (케이스), NuriGeometry의 `exact_surface_plane` (CAD 곡면의 점과 법선).

다음 작업 (이 순서를 추천한다):

1. **접촉 자리의 요소만 자동으로 나누기.** 지금은 요소 크기가 부품 전체에서 고르다. 볼트 머리 둘레의 응력을 믿을 만하게 구하려면 필요하다.
2. **마찰 없는 접촉에서 하중이 만든 응력의 효과.** 붙임과 마찰은 된다 (작업 199, 보고서 199). 마찰 없는 접촉은 압력이 면을 따라 도는 항 (면의 기울기와 곡률)을 더해야 한다.

주의점:

- 공진에서는 고유 진동수가 0.03 %만 달라도 복소 변위가 약 1.6 % 바뀐다 (감쇠비 0.02). 다른 코드와 비교할 때는 크기 |u|도 함께 본다.
- 응답의 하중은 흔들리는 크기다. `[body] gravity`도 `steady = true`가 없으면 흔들린다고 본다.
- 재료가 적은 요소는 변위는 맞지만 기울기 (응력)는 믿을 수 없다. 응력을 새로 재는 코드를 쓰면 `element_stress_peaks`를 거친다.
- 질량은 형상 안에만 준다. 형상 밖 가상 영역에 질량을 주면 가짜 모드가 생길 수 있다.
- 기하 강성 K_σ도 형상 안에서만 적분한다 (`shape_integral`). 가상 영역을 넣으면 부품 밖의 빈 자리만 좌굴하는 모드가 수십 개 생긴다. 두꺼운 부품의 좌굴은 `max_load_factor`를 정해서 찾는다.
- CalculiX의 압력 하중 (`*DLOAD`)은 큰 변형에서 면을 따라 방향이 돈다. Nuri의 하중은 방향이 변하지 않는다. 비교할 때는 절점 힘 (`*CLOAD`)을 쓴다.
- 접촉 압력 p = ε × 파고든 깊이다. 표면 위치가 0.5 µm만 틀려도 강철에서 압력이 수백 MPa 흔들린다. 그래서 STEP은 삼각형이 아니라 CAD 곡면에서 틈을 잰다. STL 곡면에는 이 방법이 없다.
- 벌칙 강성의 계수는 접촉 20, 붙임 1000이다 (`CONTACT_PENALTY_FACTORS`). 접촉에서 키우면 경계 근처의 압력이 흔들리고, 줄이면 더 파고든다.
- 접촉의 적분점은 접촉면에서 요소가 작은 쪽에 놓는다. 큰 쪽에 놓으면 작은 요소가 덜 이어져 진동수가 0.8 %까지 낮아졌다.
- 볼트의 해는 탄성 변위 v다. 조인 쪽의 진짜 변위는 v − δ × 축이다. δ는 볼트가 다른 부품이나 고정 면과 만나는 자리의 식에만 들어가므로 (`ContactRows.shifts`) 볼트의 요소는 바뀌지 않는다.
- 마찰은 한도 τ = μp를 고정하고 푼 뒤 한도를 바꾸는 것을 되풀이한다 (보통 4번 안팎). 한도를 고정하면 접선 강성이 대칭이고 에너지가 아래로 볼록해서 지금의 풀이기와 걸음 찾기를 그대로 쓴다.
- 0이 아닌 자리가 같은 행렬을 여러 번 분해하면 `elimination_plan`을 한 번 만들어 `factorize_stiffness`에 준다. 소거 순서 찾기가 분해 시간의 절반까지 든다.
- 요소의 적분점은 `box_gauss`로 정한다 (구조 3, 열전도 2). 굽은 조각이 있는 칸은 자식 칸에서 형상 표현을 다시 뽑는다. 이어 쓰면 구멍에 닿기만 하는 칸이 걸친 칸이 되어 응력이 바뀐다 (보고서 250).
- `element_force_and_tangent`에 재료를 함수로 줄 때 접선 D는 대칭이어야 한다. 강성의 반만 셈한다.
- 오른쪽 변이 여러 개면 `solve_factored`에 행렬로 한 번에 준다. 스레드마다 따로 풀면 BLAS 스레드와 서로 막아 아주 느려진다.

## 구조 기본 예제 이어서 하기 (작업 196 다음, 2026-12-24)

목표 (사용자): 다른 구조 해석 툴의 기본 예제를 Nuri가 모두 푼다. 예제마다의 상태와 만들 순서는 [`structural-tutorials.md`](../structural-tutorials.md)에 있다.

- 지금: 64개 모두 맞음 (`crossed_tubes`는 힘을 원본의 10분의 1로 줄여 비교했다). 보고서 `docs/reports/196-structural-tutorials.md`, `docs/reports/197-heat-radiation.md`, `docs/reports/197b-heat-stress.md`, `docs/reports/197c-plasticity.md`, `docs/reports/197d-cavity-radiation.md`, `docs/reports/197e-moving-contact.md`, `docs/reports/197f-rotating-modes.md`, `docs/reports/197g-section-forces.md`, `docs/reports/197h-last-solid-tutorials.md`, `docs/reports/197i-frames.md`, `docs/reports/197j-shells.md`.
- 복사열은 `NuriHeat3D/src/radiation.jl`이다. 뉴턴 방법으로 풀고, 쌍대 해는 푼 온도의 기울기를 쓴다. 유체와 이은 고체 (`SurfaceExchange`)의 복사는 아직 없다.
- 면끼리 주고받는 복사는 `NuriHeat3D/src/cavity_radiation.jl`이다. 표면을 조각 (많아야 2000개)으로 나누고, 조각끼리 보는 비율을 재고, 되비친 열까지 푼다. 접선이 대칭이 아니라서 GMRES를 쓴다. 아직 안 되는 것: 공동과 함께 쓰는 목표 기준 세분화와 작은 특징 지우기, 흐르면서 데워지는 공기, 거울처럼 비추는 면.
- 새 키: `[body] rotation_speed` (원심력), `components = ["normal"]`, `torque`, `edge`, `point`, `[temperature]`, `[[point]]`, `buckling_mode_count`, `[mesh] fictitious_weight`. 코드: `body_loads.jl`, `edge_quadrature.jl`, `point_values.jl`.
- 새 예제를 더하는 법:
  1. `benchmarks/calculix/structural_tutorials/run_references.py`에 `@case` 함수를 더하고 돌린다.
  2. 나온 값을 `references.toml`에 옮긴다.
  3. `examples/structural_tutorials/이름.toml`을 쓰고 `benchmarks/structural_tutorials.jl`의 `TOLERANCES`에 더한다.
- 재료가 다른 부품의 열전도는 `NuriHeat3D/src/heat_assembly.jl` (이음의 식)과 `heat_assembly_case.jl` (케이스)이다. 맞닿은 면은 `NuriGrid3D/src/touching_region.jl`이 찾는다. 아직 안 되는 것: 결과의 3D 그림, 관심 값 (`[goal]`), 작은 특징 지우기.
- 열응력은 `NuriSolid3D/src/heat_case.jl`이다. NuriSolid3D는 NuriHeat3D를 모르고, 등록된 솔버를 `NuriCore.temperature_field`로 부른다. 그래서 스크립트에서 쓸 때는 `using NuriHeat3D`도 해야 한다.
- 소성은 `NuriSolid3D/src/plasticity.jl` (재료), `plastic_solve.jl` (하중 단계, 평균 응력), `positive_quadrature.jl` (적분점)이다. 적분점마다의 이력은 저장한 변위 (`PlasticHistory`)를 다시 따라가서 얻는다. 접촉이 있는 조립품의 소성은 `plastic_contact.jl`이다 (작업 241). 아직 안 되는 것: 이동 경화. 속도가 CalculiX의 약 4분의 1이다. 시간의 대부분은 요소의 조립이다.
- 크게 움직이는 접촉은 `NuriSolid3D/src/moving_contact.jl` (찾기, 식, 풀이)과 `cut_ties.jl` (잘린 요소를 이웃에 묶기)이다. 케이스에서는 `[analysis] geometric_nonlinearity`로 켠다. 자동이면 `contact_case.jl`의 `solve_assembly!`가 정한다. 아직 안 되는 것: 마찰, 볼트, 자기 자신과의 접촉, 조립품의 진동에서 쓰기.
- 부품 하나의 큰 변형 (`solve_large_deformation`)은 아직 옛 접선 강성을 쓴다. `assemble_after_change`로 바꾸면 얇은 부품의 반복이 줄어들 것이다 (접촉 풀이에서 31번 → 14번). 아직 해 보지 않았다.
- 도는 물체의 진동은 `NuriSolid3D/src/rotating_modes.jl`이다. `solid3d_modal`에 `[body] rotation_speed`를 적으면 원심 연화와 코리올리 힘을 넣는다. 아직 안 되는 것: 조립품, 흔들리는 하중의 응답, 돌지 않는 베어링.
- CalculiX로 도는 물체의 기준을 만들 때는 스레드 1개로 돌린다 (`OMP_NUM_THREADS=1`). 4개로 돌리면 값이 돌릴 때마다 다르다.
- 단면에 걸리는 힘은 `NuriSolid3D/src/section_forces.jl`이다. 응력을 적분하지 않고, 평면이 지나는 요소의 평형식에서 구한다. 요소에 걸리는 새 하중을 만들면 `AppliedLoads`에 넣어야 한다. 넣지 않으면 그 하중이 걸린 요소를 자를 때 힘이 틀린다. 아직 안 되는 것: 진동 해석의 단면, 화면에서 정하기.
- FreeCAD가 주는 단면 예제의 `.inp`는 단면 양쪽의 요소를 모두 넣어서 힘이 0으로 나온다. 한쪽만 넣는다.
- 막대는 `NuriThin3D`다 (케이스 솔버 `thin3d_static`). 입력은 점의 번호로 그린 두께 없는 선이다. `beam_section.jl` (단면), `beam_element.jl` (요소), `thin_mesh.jl` (나누기), `thin_solve.jl` (풀이), `beam_results.jl` (막대의 힘, 좌굴 확인). 결과표와 판정은 `NuriOperations/src/thin_results.jl`이다. 아직 안 되는 것: 큰 변형, 진동, 뼈대 전체의 좌굴, I 단면, 화면의 그림.
- 껍질도 `NuriThin3D`다. `shell_element.jl` (요소), `shell_section.jl` (층, 한쪽으로만 버티는 재료), `shell_mesh.jl` (사각형과 관을 나누기), `thin_contact.jl` (접촉), `shell_results.jl` (응력), `reinforcement.jl` (철근). 아직 안 되는 것: 큰 변형, 진동, 좌굴, 소성, 마찰, 많이 미끄러지는 접촉, 화면의 그림.
- 다음 후보: (1) 얇은 CAD 부품에서 두께의 가운데 면을 자동으로 만들기 (지금은 점 번호로 그린 사각형과 관만 된다). (2) 껍질의 진동과 좌굴. (3) 껍질의 큰 변형. (4) 주름진 막의 되풀이 줄이기.
- 알려진 문제: `[goal]`이 없어도 작은 특징을 찾는다. 상자가 크고 칸이 작으면 찾는 점이 너무 많다는 오류로 멈춘다 (`sample grid would have ...`). `[defeaturing] mode = "off"`를 적으면 된다.
- 화면 (NuriScreen)에는 복사열의 새 키가 아직 없다. 케이스 파일과 조작에서만 쓴다. 소성은 화면에서 푼다 (작업 225).

주의점:

- 요소보다 아주 얇은 판은 빈 자리의 가상 강성 (α = 1e-4) 때문에 뻣뻣해진다. 몫이 1 %를 넘으면 `mesh.fictitious_stiffness`로 알린다. `fictitious_weight = 1e-6`으로 줄이면 맞는다.
- 요소 하나가 웹과 플랜지를 함께 덮으면 I 단면 보가 비틀림에 뻣뻣해진다 (요소 50 mm에서 +30 %). 요소를 웹의 두께에 가깝게 줄여야 한다. 근본 해결은 껍질 요소나 그 자리만 나누기다.
- 구멍의 핀 (`components = ["normal"]`)은 CAD 곡면의 정확한 법선을 쓴다. 삼각형의 법선을 쓰면 회전이 막혀 4.6배 뻣뻣해진다.
