# CAD 만들기 이어서 하기

모델 파일로 부품과 조립품을 만드는 일을 다룬다. 쓰는 법은 [cad.md](../cad.md), 튜토리얼 표는 [cad-tutorials.md](../cad-tutorials.md)에 있다.
[인수인계 첫 문서](../handoff.md)에서 나눈 문서다 (2026-12-26). 경로는 저장소 폴더를 기준으로 적었다.

## 2026-12-26 · STEP 판독

[109 후속 검증](../reports/109-step-closed-spline.md)에서 닫힌 B-스플라인의 매듭 중복을 고쳤다. Windows의 `post_cap` 열린 변이 3개에서 0개로 줄었다.
추가 검사 30개, NuriGeometry 791개와 STEP 43개가 두 환경에서 통과했다. 추가 검사는 791개에 포함된다.
Windows의 `ex34_raised_text` 체적 차이는 원본에도 있다. 다음에는 같은 글꼴에서 두 CAD의 체적을 대조한다. 허용 오차를 유지한다.

## CAD 만들기 이어서 하기 (작업 229 다음, 2026-12-25)

먼저 읽을 것: `docs/cad.md` (쓰는 법), `docs/reports/150-cad-first-parts.md`, `docs/reports/151-cad-more-features.md`, `docs/reports/152-cad-screen.md`, `docs/reports/153-shape-image.md`, `docs/reports/154-sketch-solver.md`, `docs/reports/155-sketch-drawing.md`, `docs/reports/156-edit-imported-step.md`, `docs/reports/157-sketch-first-and-history.md`, `docs/reports/158-cad-tutorials.md`, `docs/reports/159-assembly.md`, `docs/reports/180-assembly-screen.md`, `docs/reports/181-contact-screen.md`, `docs/reports/185-contact-speed.md`, `docs/reports/186-bolted-plates-calculix.md`, `docs/reports/191-small-fillet-contact.md`, `docs/reports/197-cad-tool-tutorials.md`, `docs/reports/199-extrude-until-and-split.md`, `docs/reports/220-many-outlines.md`, `docs/reports/222-draw-on-tilted-plane.md`, `docs/reports/223-last-missing-cad-features.md`, `docs/reports/226-solidworks-first-lessons.md`, `docs/reports/227-band-along-outline.md`, `docs/reports/229-freecad-tutorials.md`, `docs/cad-tutorials.md`, `docs/screen.md`. 설계 문서: <https://claude.ai/artifact/EA7pSujekimE7LYcardXrJ>. 사용자가 2026-12-23에 정했다: 지금은 OpenCASCADE로 시작하고, 나중에 자체 Julia 엔진으로 바꾼다.

구조: 모델 파일 (TOML) → `read_model` (검사, 치수 식) → `plan_model` (모두 mm 숫자로 된 만드는 순서) → `run_engine` (엔진) → STEP → `check_step_file` (Nuri의 STEP 읽기로 면마다 이름, 넓이, 중심 확인). 엔진을 바꾸려면 `AbstractShapeEngine`의 아래 형과 `run_engine` 하나를 만든다. OpenCASCADE를 부르는 코드는 `open_cascade.jl`과 `worker/open_cascade_worker.py`뿐이다.

다음 작업 (이 순서를 추천한다):

1. **에이전트로 해 보기.** 그림 조작 `shape_image`는 작업 153으로 끝났다. 이제 Claude Code, Codex, agy가 각각 글로 된 설명만 보고 브래킷을 만들고, 그림으로 확인하고, 해석하는지 본다. 에이전트가 로그인된 PC에서 해야 한다.
2. **Windows에서 해 보기.** 사용자는 Windows PC에서 쓴다. 새 차례 (평면, 스케치, 돌출)와 작업 이력을 거기서 확인한다.
3. **접촉 해석을 더 믿을 수 있게 하기.** 승인된 조립품 계획의 세 단계 (작업 159, 180, 181)와 볼트·마찰 풀이의 속도 (작업 185)는 끝났다. 볼트로 조인 판은 약 1분 30초이고, 판정이 나온다. 볼트로 조인 판은 CalculiX와도 맞는다 (작업 186). 부품을 자른 면의 응력도 보인다 (작업 187). 볼트 머리 밑의 요소 나누기는 시험했다 (작업 191). 둥글기가 있으면 효과가 있지만 (541 MPa로 수렴), 접촉 전체를 다시 풀면 10분이 넘고, 볼트만 따로 풀면 자동 격자에서 15% 틀린다. 이어서 하려면 접촉 자리의 요소만 먼저 약 1.5 mm로 줄이고, 그 접촉 힘으로 볼트만 나눠 푼다. 둥글기가 없는 모서리는 나누어도 수렴하지 않는다. 더 빠르게 하려면 보고서 185의 "시간이 드는 자리"를 먼저 읽는다. 남은 시간의 큰 몫은 강성의 분해, 켤레기울기의 대입, 접촉의 강성 만들기이다.
4. **자체 Julia 엔진.** 평면과 원기둥의 돌출과 구멍부터 만들고, `benchmarks/bench_cad.jl`의 부품을 OpenCASCADE와 비교한다.
5. **남은 빈 기능.** `docs/cad-tutorials.md`의 "빠진 기능"은 모두 끝났다 (작업 199, 220, 222, 223, 227, 229). 튜토리얼과 상관없이 남은 것의 순서: 화면에서 질량 보이기 (밀도 칸), 스케치에서 타원과 매끈한 곡선 그리기, 식으로 정한 곡선을 `sketch`에도 넣기 (지금은 `lines`만), 안의 조립품의 치수를 쓰는 곳마다 다르게 하기.
6. **튜토리얼 더 넓히기 (원할 때).** 고른 기본 튜토리얼은 모두 만들었다 (작업 229). 더 하려면 `docs/cad-tutorials.md`의 "기본에서 뺀 것"을 본다. FreeCAD의 글과 그림은 공식 문서 저장소 (`FreeCAD/FreeCAD-documentation`)에 있다. 위키의 확인 화면을 넘지 않아도 된다. SolidWorks의 공식 도움말 (help.solidworks.com)은 Claude 앱의 브라우저로 읽을 수 있다.

주의:

- 새 기능을 더하면 `benchmarks/bench_cad_tool_tutorials.jl` (약 2분 30초, 부품 비교 101개와 조립품 6개)과 `benchmarks/bench_cad_tutorials.jl` (약 40초)을, 조립품을 고치면 `benchmarks/bench_cad_assembly.jl` (약 30초)을 돌린다. 도면의 정답과 질량을 비교한다. 모델의 치수는 도면에서 읽은 것이고, 도면의 그림과 글은 저장소에 넣지 않는다 (주소만 적는다).
- 엔진이 넓이가 음수인 면을 만들고도 올바르다고 답할 때가 있다 (이은 입체의 껍질). `finish()`가 면마다 넓이를 보고 `invalid_shape`를 낸다.
- 다시 만들면 면 번호가 바뀐다. 화면은 고른 면을 이름으로 다시 찾는다 (`app.js`의 `sameFaces`). 번호를 오래 들고 있지 않는다.
- 브라우저 시험에서 면을 고르기 전에 새 형상이 화면에 나올 때까지 기다린다. `model.building`이 끝난 뒤에도 형상은 조금 늦게 온다.
- 사용자가 정한 차례 (2026-12-24): 빈 화면 → 평면이나 면 고르기 → 스케치 → 돌출이나 회전. 스케치를 시작할 때 3D 입체가 먼저 나오면 안 된다. 작업 이력은 NX의 부품 이력처럼 만든 차례로 보이고, 끄고, 돌아가고, 뒤에서부터 지울 수 있어야 한다.
- 기대는 작업은 `feature_users` (`build_plan.jl`)가 찾는다. 새 작업의 키가 다른 작업이나 면 이름을 가리키면 `feature_uses`가 그 키를 읽는지 확인한다.
- 면의 가로와 세로는 세 곳에 같은 식이 있다: `face_axes.jl`, `open_cascade_worker.py`의 `Frame`, `web/face_frame.js`. 하나를 고치면 모두 고친다.
- 다시 하기의 내용은 `.nuri/history/<케이스>/undone`에 있다. 새로 고치면 지워진다.
- 스케치 화면은 세 파일이다: `web/sketch_data.js` (표를 고치는 함수, 화면 없음), `web/sketch_marks.js` (치수선의 자리), `web/sketch_editor.js` (도구, 끌기, 풀기). 그리는 동안 `view3d.js`의 `flat`이 마우스를 받는다. 자리는 늘 조작 `sketch_solve`가 정한다. 고침은 `change(edit)`로 하나씩 차례로 하고, 조건이 맞지 않으면 넣지 않는다. 시험은 `packages/NuriScreen/test/browser/sketch_check.js`를 손으로 돌린다.
- 스케치의 "그리기 끝"과 "되돌리기"는 풀이를 기다리는 동안에도 켜 둔다 (`queue`, `showEnd`). 끄면 그린 직후의 누르기가 사라진다. Playwright의 `locator.click()`은 단추가 켜지기를 기다려서 이 문제를 숨긴다. 그래서 `history_check.js`는 이 단추를 `page.mouse.click`으로 누른다.
- 작업 157의 차례 (평면, 스케치, 돌출, 다시 열기, Ctrl+Z, Ctrl+Y, 끄기)는 리눅스의 Firefox 162에서도 확인했다 (Selenium).
- 조립품: 파일 읽기 `assembly_file.jl`, 맞춤 풀이 `mate_solver.jl` (순수 Julia), 부품의 면 찾기 `place_parts.jl`, 만들기 `build_assembly.jl`. 맞춤은 적힌 차례로 하나씩 더하며 푼다. 두 면이 정확히 거꾸로 서 있으면 기울기가 0이라 풀이가 멈춘다. 그래서 부품을 90도나 180도 돌려 놓고 다시 푼다 (`RESTART_TURNS`). 새 맞춤은 `MATE_TYPES`와 `mate_residual`에 더한다.
- 조립품 화면: `web/assembly.js`, `web/panels/assembly.js`, 맞춤을 고르는 막대는 `web/model_guide.js`의 `fillMateBar`. 시험은 `packages/NuriScreen/test/browser/assembly_check.js` (약 1분 40초). STEP을 만드는 동안에도 사용자가 다음 면을 누른다. 그래서 고르기는 조작을 부르기 전에 지운다.
- 접촉 해석 화면: 조작 `contact_find` (`contact_ops.jl`)가 `NuriSolid3D.touching_parts`를 부른다. 격자를 만들지 않고 면의 표본에서 틈을 잰다. 결과의 표면은 부품마다 따로 재고 이어 붙인다 (`joined_fields`). 맞닿은 두 면은 같은 자리에 있어서 섞어 재면 값이 틀린다. 단면의 표본 (`inner_samples`)도 부품마다 격자가 하나다. 자리는 `volume`의 `grids`에 있고 값은 그 순서대로 이어진다. 화면은 `section.js`의 `cutParts`가, 조작은 `result_probe.jl`의 `inner_cell`이 읽는다. 시험은 `packages/NuriScreen/test/browser/contact_check.js` (약 1분 30초).
- 부품 숨기기는 `view3d.js`의 `hideFaces`다. 면 색의 투명도가 0이면 그리지도, 고르지도 않는다.
- 다 정해진 점은 끌지 않는다. 풀게 하면 조건은 맞지만 뒤집힌 다른 답으로 옮겨 갔다.
- 케이스는 만들어진 STEP을 읽는다. 모델 파일을 고친 뒤 `model_build`를 부르지 않으면 앞의 형상을 푼다. 케이스에서 모델 파일을 바로 읽는 것은 아직 없다.
- OpenCASCADE의 STEP 쓰기는 위치 변환이 붙은 면의 이름을 빠뜨린다. 그래서 파일의 `ADVANCED_FACE`에 순서대로 다시 적고, 읽어서 확인한다.
- 맞닿은 두 면이 한 평면에 있어도 합치지 않는다. 합치면 면 하나에 이름이 둘이 된다. 그 이음매에 닿는 둥글기는 실패할 수 있다.
- 한 바퀴 돌린 회전에서는 엔진의 이력 (`Generated`)에 축에 수직인 평면이 빠진다. 선의 가운데 점이 놓인 면을 찾아 이름을 붙인다.
- 되풀이와 거울은 앞 작업의 입체를 `tools`에서 꺼내 옮긴다. 새 작업이 살을 더하거나 파내면 `apply_tool`을 부른다. 그러면 되풀이할 수 있다.
- 새 작업이나 키를 더할 때는 `FeatureKey`의 `kind`를 정한다. 화면은 `kind`로 칸을 만든다. 새 `kind`면 `web/panels/feature.js`의 `FIELDS`에 칸을 더하고, 키의 한국어 이름은 `KEY_TEXTS`에 적는다.
- 기준 평면 (`plane`)의 좌표는 처음 평면의 가로와 세로를 함께 돌린 것이다. 비스듬한 면의 좌표 (`Frame`)와 식이 다르다. `model_read`의 `planes`가 처음 자리, 띄우는 거리, 축과 각을 주고, 화면 (`web/face_frame.js`의 `placeFrame`)이 엔진의 `Frame`과 같은 식으로 자리를 셈한다. 하나를 고치면 다른 하나도 고친다. 세 점을 지나는 평면 (`points_mm`)은 `Frame.through`와 `pointsFrame`이 같은 식이다. 면에서 시작한 평면은 지금 형상에 그 면이 있어야 화면에 보인다.
- 매끈한 곡선의 식은 두 곳에 있다: `smooth_curve.jl`과 `web/sketch_data.js`의 `smoothCurve`. OpenCASCADE의 `GeomAPI_Interpolate`와 같은 곡선이다. 하나를 고치면 다른 하나도 고친다.
- OpenCASCADE는 축의 밑동을 빙 두른 오목한 둥글기의 경계를 STEP에 거꾸로 적는다. NuriGeometry의 `turned_faces`가 이웃한 면과 방향을 견주어 고친다.
- OpenCASCADE의 기본 부피 함수 (`VolumeProperties`)는 비튼 곡면에서 3.5%, 매끈한 곡선에서 민 면에서 0.5% 틀릴 수 있다. 오차를 정해 주는 같은 이름의 함수도 틀린다. 워커의 `exact_volume`은 굽은 면에 `VolumePropertiesGK` (조각마다 적분)를 쓴다. 이 함수는 면의 테두리를 나누지 않아서, 테두리가 긴 곡선인 평평한 면에서 틀린다 (부품 전체로 0.01%). 그래서 평평한 면은 오차를 정한 `SurfaceProperties`의 넓이로 셈한다 (작업 229). 알리는 부피와 겹친 부피는 이것으로 잰다. 빠른 `volume_of`는 "형상이 바뀌었는가"를 볼 때만 쓴다. 기준값을 만들 때도 `VolumePropertiesGK`를 쓴다.
- STEP을 다시 읽은 넓이나 부피가 1% 넘게 다르면, 더 촘촘하게 (대각선의 2e-5) 한 번 더 읽는다 (`READING_TOLERANCES`). 큰 판의 작은 둥글기는 처음 촘촘함으로 1%를 넘는다. 그래도 다르면 `step_check` 오류다.
- 식으로 정한 곡선 (`formula_curve.jl`)은 Julia가 점을 고르고 워커가 매끈한 곡선으로 맞춘다. 식을 아는 것은 Julia뿐이다. 엔진을 바꿔도 점의 목록만 받으면 된다.
- 윤곽을 띄우는 일은 워커의 `moved_wire` 하나가 한다 (`widen`, `band`, `inset`이 쓴다). 원은 직접 만든다. OpenCASCADE의 `BRepOffsetAPI_MakeOffset`은 반지름 1 mm 이하의 원을 안으로 띄우면 프로그램째 죽는다 (실측).
- 되풀이한 둥글기는 워커의 `apply_copies`가 복사한 자리마다 다시 만든다. 모서리의 두 면 이름을 복사본의 이름으로 바꾸어 찾는다.
- 조립품 안의 조립품은 `placed_pieces`가 부품의 목록으로 편다. 안의 조립품을 먼저 풀고, 바깥에서는 한 덩어리로 다룬다. 입체의 이름은 `묶음/부품`이다. 화면에서 부품을 찾을 때는 `partOf` (첫 `/`의 앞)를 쓴다.
- 가는 스프링의 STEP을 읽는 데 오래 걸린다 (선 지름 2 mm, 세 바퀴에 삼각형 62만 개, 약 37초). 나선 곡면을 너무 잘게 나누는 탓이다.
- 그림 (`shape_image`)은 순수 Julia로 그린다 (`shape_drawing.jl`). 보는 방향, 밝기, 색은 `web/view3d.js`와 같은 값을 따로 적었다. 하나를 고치면 다른 하나도 고친다.
- 조작의 답에 `image_file` (PNG 경로)이 있으면 MCP 서버가 그림도 함께 보낸다. 결과 그림 (`result_image`)도 이 칸과 `png_bytes`를 쓰면 된다.
- 화면을 고치면 `node packages/NuriScreen/test/browser/model_check.js` (약 1분)와 `tool_tutorial_check.js` (약 1분)를 돌린다. 뒤의 것은 튜토리얼 모델의 작업 약 600개를 화면의 칸에 넣었다가 그대로 꺼내어, 칸이 값을 잃지 않는지 본다.
- 엔진 시험은 `NURI_CAD_PYTHON`이 있을 때만 돈다. 매일 전체 시험에도 이 변수를 주어야 한다.
- 가져온 STEP (`import`)의 면 이름은 Nuri의 면 번호다. `build_model`이 Nuri가 읽은 면의 넓이와 중심을 엔진에 넘기고, 엔진은 같은 순서인지 확인한다. 다르면 `import_differs`다. 경로는 `find_file`이 찾는다. 조작은 프로젝트 폴더 밖의 파일을 막는 함수를 넘긴다.
- 디피처링: CAD의 "면 지우기" (`remove`)는 작업 이력에서 하나씩 끄고 켠다. 해석의 자동 디피처링 (`[defeaturing]`)이 지운 특징은 해석의 결과 패널에서 하나씩 되살린다 (작업 166).
- Windows에서는 화면 열기, 새 모델, 치수 고치기만 확인했다. 스케치 그리기와 STEP 고치기는 해 보지 않았다.
