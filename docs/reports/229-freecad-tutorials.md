# 229 보고서: 남은 FreeCAD 튜토리얼 5개

고른 기본 튜토리얼 가운데 만들지 못한 다섯 개를 모두 만들었다. 이제 `docs/cad-tutorials.md`의 "아직 만들지 않음"은 0개다.

## 구현한 것

- **글과 그림을 읽는 길.** FreeCAD 조직의 공식 문서 저장소 (<https://github.com/FreeCAD/FreeCAD-documentation>)에 위키의 글과 그림이 있다. 저장소를 내려받아 읽었다. 위키의 확인 화면은 넘지 않았다. 글과 그림은 Nuri 저장소에 넣지 않았다.
- **모델.** `examples/cad/tutorials/freecad/`에 있다.

| 튜토리얼 | 모델 |
|---|---|
| Basic Part Design Tutorial | `basic_part_design` |
| Basic Attachment Tutorial | `attachment` |
| PartDesign tutorial | `handle`, `star` |
| Bearing holder (Part I) | `bearing_holder` |
| Tutorial KinematicAssembly | `slider_crank/` (부품 4개와 조립품) |

- **세 점을 지나는 기준 평면.** Basic Attachment Tutorial에 필요했는데 없던 기능이다. `plane` 작업에 `points`를 적는다. 화면의 "기준 평면" 칸에도 "세 점을 지나게"가 있다. 이 평면에 스케치하고, 이 평면으로 자를 수 있다.
- **부피를 재는 방법을 고쳤다.** "겪은 문제"에 적었다.
- **단계별 비교.** 벤치마크 자료의 `until`은 그 작업까지만 만들어 비교한다.

## 테스트 결과

| 모델 | Nuri (mm³) | CadQuery (mm³) | 차이 |
|---|---|---|---|
| `basic_part_design` | 18,507.8570 | 18,507.8570 | 0.0000% (손 계산도 같음) |
| `attachment` | 76,666.6667 | 76,666.6667 | 0.0000% |
| `handle` | 101,245.8043 | 101,245.8043 | 0.0000% |
| `star` | 11,715.3266 | 11,715.3266 | 0.0000% |
| `bearing_holder`, 둥글기 전까지 | 130,020.2595 | 130,020.2569 | 0.0000% |
| `bearing_holder`, 둥글기까지 | 132,130.96 | 132,128.20 | 0.0021% |
| `bearing_holder`, 끝까지 | 84,917.14 | 84,911.48 | 0.0067% |
| `slider_crank`, 부품 4개의 자리 | | | 0.0000 mm |

- 모든 부품의 크기와 자리 (상자)가 0.0001 mm 안에서 같다.
- `slider_crank`는 크랭크를 60도로 놓았다. 미끄러지는 부품의 자리가 식 (60 − √3300 = 2.5544 mm)과 같다. 남은 자유도는 0이고 겹친 부품은 없다.
- 세 점을 지나는 평면: 모퉁이의 사면체를 자른 부피가 손 계산 (300 mm³)과 상대 차이 1e-9 안에서 같다. 화면이 셈한 자리와 형상 엔진의 자리의 차이는 1e-8 m보다 작다.
- 통과: NuriCAD, NuriOperations, NuriScreen, 정리 규칙의 시험. CAD 비교 4개: `bench_cad_tool_tutorials.jl` (340개), `bench_cad_tutorials.jl`, `bench_cad_assembly.jl`, `bench_cad.jl`. 브라우저: `tool_tutorial_check.js`, `model_check.js`.
- FreeCAD를 돌린 값은 아니다. 글과 그림의 치수로 CadQuery에서 만들어 쟀다. CadQuery도 OpenCASCADE를 쓴다.
- 시험하지 않은 것: Windows, Firefox.

## 느리거나 덜 정확한 것

- 둥글기가 여러 개 만나는 부품의 부피는 0.01%까지 불확실하다. OpenCASCADE가 둥글기의 경계를 최대 0.0008 mm 어긋나게 만든다. `bearing_holder`에서 메모리의 형상은 84,917.14 mm³이고, 같은 형상을 STEP으로 적었다가 읽으면 84,911.73 mm³이다. 뒤의 값은 CadQuery와 0.0003% 다르다.
- 굽은 면의 부피 적분에도 작은 오차가 남는다. 같은 형상을 x, y, z 방향으로 따로 재면 0.001% 다르다.

## 명세와 다른 점

- `slider_crank`의 부품 크기는 Nuri가 정했다. 튜토리얼의 글에 크기가 없다.
- `bearing_holder`에서 깎아 낸 자리의 지름 (24 mm)은 Nuri가 정했다. 기둥 윗면의 반지름은 글 (12 mm)과 그림 (11 mm)이 다르다. 그림을 따랐다.
- Bearing holder Part II는 같은 부품을 다른 순서로 만드는 글이다. 따로 만들지 않았다.

## 겪은 문제

- **부피가 0.01% 작게 나왔다.** 둥글기를 넣은 `bearing_holder`는 면의 넓이가 CadQuery와 모두 같은데 부피만 달랐다. 면마다 나누어 재 보니 평평한 면 두 개가 틀렸다. `VolumePropertiesGK`는 면의 안쪽을 나누어 적분하지만 테두리는 나누지 않는다. 테두리에 긴 곡선이 있으면 평평한 면에서도 틀린다. 이제 평평한 면은 테두리도 나누는 넓이 적분으로 셈한다. 둥글기까지 만든 STEP에서 Nuri와 CadQuery의 차이가 0.0076%에서 0.000001% 아래로 줄었다.
- 이 오류를 다시 보이는 작은 모델은 찾지 못했다. 그래서 따로 시험을 만들지 못했다. `bearing_holder`의 비교가 있지만, 그 허용 차이 (0.02%)는 이 오류보다 크다.
- 화면에서 새 기준 평면을 "세 점을 지나게"로 바꾸어도 처음 기울기 (y축 둘레로 30도)가 남았다. 그러면 평면이 세 점을 지나지 않는다. 브라우저 시험이 찾았다. 이제 바꿀 때 기울기를 비운다.
- 조립품의 기준값에서 받침의 핀을 빠뜨렸다. 비교에서 받침의 자리가 1.93 mm 달라서 찾았다. Nuri의 모델이 아니라 CadQuery 쪽의 실수였다.

## 질문

- 없다.
