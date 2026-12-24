# 197 보고서: 다른 CAD의 기본 튜토리얼을 Nuri CAD로 만들기

다른 CAD의 공식 기본 튜토리얼을 골라 Nuri CAD로 만들고, 그 툴에서 만든 값과 비교했다. 만들 수 없던 것은 기능을 더해 채웠다. 표와 고른 기준은 `docs/cad-tutorials.md`에 있다.

## 구현한 것

- **튜토리얼 모델** (`examples/cad/tutorials/`): build123d, CadQuery, FreeCAD, SolidWorks의 부품과 조립품. 파일의 첫 줄에 튜토리얼의 주소가 있다.
- **기준값** (`benchmarks/data/cad_tutorials.toml`): 튜토리얼의 코드를 build123d와 CadQuery에서 돌려 쟀다. 만드는 법은 `benchmarks/cad_tutorials/README.md`에 있다.
- **새 작업** (`feature_types.jl`, `build_plan.jl`, `open_cascade_worker.py`): `plane` (기울인 기준 평면), `sweep` (길이나 나선을 따라 밀기), `draft` (빼기 기울기), `text` (글자).
- **있던 작업에 더한 것**: 겹친 곳만 남기기 (`common`), 비틀며 밀기 (`twist`), 면의 테두리 그대로 밀기 (`outline`), 셋 이상의 `loft`와 매끈한 `loft`, 바깥 껍질과 닫힌 껍질과 둥근 모서리, 면에 비추는 `mirror`, 매끈한 곡선과 베지에 곡선.
- **화면** (`web/panels/feature.js`, `web/sketch_data.js`): 새 작업과 키의 칸. 매끈한 곡선이 있는 스케치를 열어 보이고, 점을 끌거나 지운다.
- **STEP 읽기의 오류 두 가지를 고침** (NuriGeometry): 아래 "겪은 문제".

## 테스트 결과

| 비교 | 결과 |
|---|---|
| 부품 모델 92개의 부피 | 83개는 0.0005% 안. 가장 큰 차이 0.012% (`dust_adapter`, 비스듬한 곡면) |
| 부품 모델 92개의 상자 크기와 자리 | 모두 0.0001 mm 안 |
| 문틀 조립품 (부품 10개)의 자리 | 모두 0.0000 mm |
| 경첩 상자 (부품 5개, 닫힘과 110도 열림)의 자리 | 모두 0.0000 mm |
| 새 기능의 부피와 손 계산 | 기울인 구멍, 굽은 관, 껍질, 겹친 곳 1e-6 안. 나선 1e-3 안, 비튼 기둥 1e-4 안 |

- 통과: NuriCAD, NuriGeometry, NuriOperations의 시험, `bench_cad_tool_tutorials.jl`, `bench_cad.jl`, `bench_cad_tutorials.jl`, `bench_cad_assembly.jl`.
- 통과한 브라우저 시험 (Chromium): `tool_tutorial_check.js` (새로 만듦), `model_check.js`, `sketch_check.js`, `history_check.js`, `tutorial_check.js`, `assembly_check.js`. 새 시험은 튜토리얼 모델의 작업 약 600개를 화면의 칸에 넣었다가 꺼내어 값이 그대로인지 본다.
- 시험하지 않은 것: Windows, Firefox.

### 비교의 한계

build123d와 CadQuery도 OpenCASCADE를 쓴다. 이 비교는 같은 모양을 만들었는지를 보인다. 엔진의 계산이 맞는지는 Nuri가 STEP을 다시 읽어 재는 부피, 손 계산, Too Tall Toby 도면의 정답으로 본다. FreeCAD와 SolidWorks의 값은 글에 적힌 순서를 CadQuery로 만들어 잰 것이다.

## 느리거나 덜 정확한 것

| 무엇 | 값 | 까닭 |
|---|---|---|
| 가는 스프링의 STEP 읽기 (선 지름 2 mm, 세 바퀴, 지름 22 mm) | 약 37초, 삼각형 62만 개 | 나선 곡면을 필요보다 잘게 나눈다. 고치지 않았다 |
| 같은 스프링의 허용 오차를 0.05 mm로 키웠을 때 | 법선을 구하지 못함 | 거친 삼각형이 서로 닿는다 |
| `dust_adapter`의 부피 | −0.012% | 확인하지 않음. 곡면을 적는 식이 build123d와 달라서로 보인다 |

## 명세와 다른 점

- 명세 문서는 없다. 사용자가 1D, 3D 구조, CAD도 OpenFOAM처럼 표를 만들라고 했다 (2026-12-24).
- 어떤 튜토리얼이 "기본"인지는 이 작업에서 정했다.
- 튜토리얼 7개는 크기를 확인하지 못해 만들지 않았다.
- 새 기능 없이 돌아가는 방법으로 만든 튜토리얼이 있다. `docs/cad-tutorials.md`의 "빠진 기능"에 적었다.

## 겪은 문제

| 문제 | 까닭 | 한 일 |
|---|---|---|
| 스프링의 STEP을 읽는 데 몇 분이 걸린다 | 가까운 삼각형을 찾는 상자 나무가 나뉘지 않고 있었다. Julia 1.13의 `partialsort!`가 긴 목록을 앞뒤로 나누지 않는다. 답은 맞고 느리기만 하다 | 직접 만든 나누기 (`put_smaller_first!`)로 바꾸었다. 한 번 찾을 때 보는 상자가 1,812개에서 106개로 줄었다. STEP과 STL 형상을 쓰는 모든 해석에 해당한다 |
| 축의 밑동에 둥글기를 넣으면 STEP을 다시 읽은 부피가 다르다 | OpenCASCADE가 그 면의 경계를 거꾸로 적는다 | 이웃한 면과 방향을 견주어 바로잡는다 (`turned_faces`). OpenCASCADE로 만든 시험 파일 `boss_fillet.step`을 더했다 |
| CadQuery 톱니바퀴의 기준 부피가 3.5% 작다 | OpenCASCADE의 부피 함수가 비튼 곡면에서 틀린다 | 오차를 정한 설정의 값을 썼다. 단면의 넓이 × 높이와 같다 |
| 얇은 판의 접시머리 구멍이 오류가 된다 | 원뿔만으로 판이 다 뚫려서 곧은 구멍이 파낼 것이 없다 | 오류로 보지 않는다 |
| 키 캡의 껍질이 실패한다 | 엔진의 빠른 방법이 비스듬한 면에서 실패한다 | 다른 방법으로 한 번 더 해 보고, 둥근 모서리를 고를 수 있게 했다 |

## 질문

없다.
