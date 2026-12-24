# 다른 CAD 튜토리얼의 기준값 만들기

`benchmarks/data/cad_tutorials.toml`의 값은 튜토리얼을 그 툴에서 만들어 잰 것이다. 튜토리얼의 코드와 그림은 저장소에 넣지 않는다.

```
python3 -m venv ref && ref/bin/pip install build123d==0.15.0 cadquery==2.8.0
pip download --no-deps --no-binary :all: build123d==0.11.1 build123d==0.15.0   # 한 번에 하나씩. docs/ 폴더가 들어 있다
ref/bin/python measure_references.py build123d_intro <build123d-0.11.1>/docs intro.json
ref/bin/python measure_references.py build123d_steps <build123d-0.15.0>/docs steps.json
ref/bin/python measure_references.py hinged_box <build123d-0.15.0>/docs hinged_box.json
ref/bin/python measure_references.py cadquery <cadquery-2.3.0>/doc cadquery.json
ref/bin/python measure_references.py door <cadquery-2.3.0>/doc door.json
ref/bin/python measure_references.py drawn - drawn.json
```

- FreeCAD와 SolidWorks의 튜토리얼에는 코드가 없다. `drawn`이 글에 적힌 순서대로 CadQuery로 만든다. FreeCAD를 돌린 값이 아니다. FreeCAD의 글과 그림은 공식 문서 저장소 <https://github.com/FreeCAD/FreeCAD-documentation>에서 읽는다.
- `until`이 있는 부품은 그 작업까지만 만들어 비교한다 (`bearing_holder`). 어느 단계에서 달라지는지 보려는 것이다.
- CadQuery의 "Cycloidal gear"는 OpenCASCADE의 부피 함수가 기본 설정에서 1545.858 mm³을 준다. 비튼 곡면에서 틀린 값이다. 오차를 정해 주는 설정에서 1602.213 mm³이고, 단면의 넓이 × 높이가 1602.2 mm³이다. 자료에는 1602.213을 적었다.
- 부피는 `VolumePropertiesGK`로 잰다 (오차 1e-6, 조각마다 적분). 기본 함수는 매끈한 곡선에서 민 면에서 최대 0.5% 틀린다: 식으로 만든 타원 기둥이 3125.2 mm³으로 나온다 (정확한 값 3141.59). 이 방법도 둥글기가 많은 부품에서 0.01%까지 틀릴 수 있다 (보고서 228).
- 조립품은 부품마다 겉면의 무게중심 (`skin_center`)을 적었다. 고정한 부품의 좌표에서 잰 값이다.
