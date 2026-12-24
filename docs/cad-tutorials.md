# 다른 CAD의 기본 튜토리얼을 Nuri CAD로 만들기 (2026-12-24)

- **목표 (사용자, 2026-12-24):** 다른 CAD의 기본 튜토리얼을 Nuri CAD로 모두 만들 수 있어야 한다. 안 되는 것은 차례로 채운다.
- **고른 기준 (작업 197에서 정함):** 툴의 공식 문서가 첫 사용자에게 권하는 부품과 조립품 튜토리얼. 누구나 읽을 수 있고, 크기가 글이나 코드로 적혀 있어 답을 숫자로 확인할 수 있는 것.
- **기본에서 뺀 것:** 도면 그리기, 그림 꾸미기, 재질 표, 프로그래밍 방법, STL에서 형상 되살리기, 판금 전용 기능, 자유 곡면 만들기.
- **"맞음"은 Nuri로 만들어 숫자를 비교하고 벤치마크로 남긴 것만 적는다.**

| 상태 | 수 |
|---|---|
| 맞음 | 부품 튜토리얼 111개, 조립품 튜토리얼 4개 |
| 아직 만들지 않음 | 0개 |
| 안 됨 (기능이 빠져서 만들 수 없음) | 0개 |

## 맞음

벤치마크: `benchmarks/bench_cad_tool_tutorials.jl` (Too Tall Toby는 `benchmarks/bench_cad_tutorials.jl`). 모델: `examples/cad/tutorials/`. 모델 파일의 첫 줄에 튜토리얼의 주소가 있다.

| 툴과 튜토리얼 | 튜토리얼 수 | 만든 모델 | 부피 차이의 최대 | 모델의 폴더 |
|---|---|---|---|---|
| Too Tall Toby 연습 도면 (도면에 질량의 정답이 있음) | 13 | 13 | 도면의 허용차 안 (보고서 158) | `examples/cad/tutorials/` |
| build123d "Introductory Examples" 1~36 | 36 | 36 | 0.002% (글자) | `build123d_intro/` |
| build123d 단계별 튜토리얼 | 10 | 12 | 0.005% (`key_cap`) | `build123d_steps/` |
| CadQuery "Examples" | 40 | 36 | 0.009% (`tagged_prism`) | `cadquery/` |
| FreeCAD 문서의 부품 튜토리얼 | 9 | 11 | 0.007% (`bearing_holder`) | `freecad/` |
| SolidWorks Teacher Guide의 부품 실습 | 2 | 2 | 0.000% | `solidworks/` |
| SolidWorks 도움말의 첫 부품 (Tutor1) | 1 | 1 | 0.000% | `solidworks/` |
| 조립품: CadQuery 문틀 (부품 10개) | 1 | 부품 5종 + 조립품 | 자리 차이 0.0000 mm | `door/` |
| 조립품: build123d 경첩 상자 (부품 5개, 닫힘, 110도 열림, 조립품 안의 조립품) | 1 | 부품 5종 + 조립품 3개 | 자리 차이 0.0000 mm | `hinged_box/` |
| 조립품: SolidWorks 도움말의 첫 조립품 (Tutor1과 Tutor2) | 1 | 부품 2종 + 조립품 | 자리 차이 0.0000 mm | `solidworks/` |
| 조립품: FreeCAD Kinematic Assembly (미끄럼 크랭크) | 1 | 부품 4종 + 조립품 | 자리 차이 0.0000 mm | `freecad/slider_crank/` |

- 부품은 부피 (0.02%), 상자의 크기와 자리 (0.02 mm), 입체의 수를 본다. 조립품은 부품마다 겉면의 무게중심을 본다 (0.02 mm).
- CadQuery "Examples"의 40개 가운데 4개는 build123d의 예제나 다른 모델과 같은 모양이라 따로 만들지 않았다: Plate with Hole (예제 2), Polylines (예제 8), Offsetting wires #1 (예제 25의 1/10 크기), Offsetting wires #2 (`counterbore`).
- 차이가 0.001%보다 큰 모델은 5개다 (`tagged_prism`, `bearing_holder`, `key_cap`, `until_last`, `braille`).
- `bearing_holder`는 둥글기를 넣기 전까지 같다 (차이 0.0000%). 둥글기를 넣으면 0.007% 다르다. 까닭은 보고서 229에 있다.
- 작업 223에서 부피를 재는 방법을 고쳤다. OpenCASCADE의 기본 방법은 매끈한 곡면에서 틀린다 (본 것 가운데 최대 0.5%). 기준값도 같은 방법으로 쟀기 때문에 10개를 다시 쟀다. 가장 많이 바뀐 것은 `dust_adapter`다 (39,065.83 → 38,948.73 mm³, −0.3%). Nuri의 자체 STEP 읽기로 잰 부피도 새 값과 맞는다.
- `tagged_prism`은 기준값 쪽이 틀렸다 (정확한 값 4072.14, 기준 4072.53, Nuri 4072.15 mm³).

### 비교의 한계

- **build123d, CadQuery, FreeCAD도 OpenCASCADE를 쓴다.** Nuri도 지금은 같은 엔진을 쓴다. 그래서 이 비교는 "같은 모양을 만들었다"를 보이지만, 엔진의 계산이 맞다는 증거는 아니다.
- 엔진과 상관없는 확인은 두 가지다. Nuri가 만든 STEP을 자체 코드로 다시 읽어 부피와 면의 넓이를 본다. Too Tall Toby의 정답은 도면에 적힌 값이다.
- FreeCAD와 SolidWorks의 값은 그 툴을 돌린 것이 아니다. 튜토리얼의 글에 적힌 순서와 크기를 CadQuery로 만들어 쟀다.
- FreeCAD Kinematic Assembly의 글에는 부품의 크기가 없다. 크기는 Nuri가 정했다. 그래서 이 조립품은 맞춤과 움직임을 확인할 뿐이다. 답은 미끄럼 크랭크의 식이다.
- `bearing_holder`에서 글과 그림에 없는 값은 Nuri가 정했다 (깎아 낸 자리의 지름 24 mm). 글과 그림이 다른 기둥 윗면의 반지름은 그림의 11 mm를 썼다 (글은 12 mm).
- 경첩 상자에서는 가져온 M6 나사를 뺐다. 나사의 형상 파일이 튜토리얼 밖에 있다.
- 문틀 튜토리얼에는 부품이 겹치는 곳이 두 군데 있다 (0.1 × 6 × 3 mm). Nuri의 겹침 확인이 찾았다. 튜토리얼의 크기가 원래 그렇다.

## 작업 197에서 채운 기능

처음에는 아래 기능이 없어서 많은 튜토리얼을 만들 수 없었다.

| 채운 기능 | 모델 파일에서 | 쓰는 튜토리얼의 예 |
|---|---|---|
| 기울인 기준 평면 | `type = "plane"` | `ex22_tilted_holes`, `rotated_plane` |
| 길이나 나선을 따라 밀기 | `type = "sweep"` | `ex14_sweep`, `wire_hook`, `spiral_ramp` |
| 매끈한 곡선, 베지에 곡선 | `spline`, `bezier`, 스케치의 `via` | `ex12_spline_edge`, `ex30_bezier_edge`, `spline` |
| 셋 이상의 단면 잇기, 매끈하게 잇기 | `loft`의 `profiles`, `smooth` | `until_last` |
| 빼기 기울기 | `type = "draft"` | `key_cap` |
| 바깥 껍질, 닫힌 껍질, 둥근 모서리 | `shell`의 `side`, `corners` | `shell_outside`, `bottle` |
| 글자 | `type = "text"` | `ex34_raised_text` |
| 비틀며 밀기 | `extrude`의 `twist` | `cycloidal_gear` |
| 면의 테두리를 그대로 밀기 | `extrude`의 `outline` | `dust_adapter` |
| 겹친 곳만 남기기 | `operation = "common"` | `knob`, `whiffle_ball` |
| 기울인 면에 비추기 | `mirror`의 `face` | `ex17_mirror_on_face`, `mirror_on_face` |

## 작업 199, 220, 222, 223, 227, 229에서 채운 기능

작업 197에서 돌아가는 방법으로 만들었던 튜토리얼을 새 기능으로 다시 만들었다. 부피, 크기, 자리는 기준값과 같다.

| 채운 기능 | 모델 파일에서 | 쓰는 튜토리얼 |
|---|---|---|
| 다음 면까지 밀기 | `extrude`의 `distance = "next"` | `ex36_until_next`, `until_next`, `until_face` |
| 고른 면까지 밀기 | `extrude`의 `until` | 튜토리얼에는 아직 쓰지 않았다. 손 계산과 비교한 시험이 있다 |
| 윤곽을 일정한 거리로 띄우기 | `extrude`의 `widen`, `widen_corners` | `ex25_offset_outlines` |
| 평면으로 자르기 | `type = "split"` | `ex27_half_plate`, `split` |
| 한 스케치에 떨어진 윤곽 여러 개 (작업 220) | `sketch`에 닫힌 윤곽을 여럿 그린다 | `ex31_nested_patterns` |
| 기울인 평면에 마우스로 그리기 (작업 222) | 화면에서 기준 평면을 고르고 그린다 | `ex22_tilted_holes` |
| 식으로 정한 곡선 (작업 223) | `lines`의 `formula`, `range` | `cycloidal_gear` |
| 구멍을 띄운 테두리의 모퉁이마다 뚫기 (작업 223) | `hole`의 `inset` | `counterbore` |
| 둥글기까지 되풀이하기 (작업 223) | `pattern`과 `mirror`의 `features`에 `fillet`, `chamfer` | 없다. 손 계산과 비교한 시험이 있다 |
| 조립품 안의 조립품 (작업 223) | `part`의 `file`에 조립품 | `hinged_box/assembly_nested` |
| 면의 테두리와 그것을 띄운 선 사이의 띠 (작업 227) | `extrude`의 `band` | `tutor2` |
| 세 점을 지나는 기준 평면 (작업 229) | `plane`의 `points` | `attachment` |

- 앞의 문서는 둥글기 되풀이가 `lego_brick`에 필요하다고 적었다. 틀린 말이었다. 그 튜토리얼에는 둥글기가 없다.

## 빠진 기능

지금 알려진 것은 없다. 작업 197, 226, 229에서 찾은 것은 모두 채웠다.

## 아직 만들지 않음

없다. 마지막 다섯 개 (모두 FreeCAD)는 작업 229에서 만들었다. 글과 그림은 FreeCAD의 공식 문서 저장소 (<https://github.com/FreeCAD/FreeCAD-documentation>)에서 읽었다. 위키와 내용이 같고, 내려받을 수 있다.

Bearing holder의 두 번째 글 (Part II)은 같은 부품을 다른 순서로 만든다. 따로 만들지 않았다.

## 기준값 다시 만들기

`benchmarks/cad_tutorials/README.md`에 순서가 있다. 튜토리얼의 코드와 그림은 저장소에 넣지 않는다.
