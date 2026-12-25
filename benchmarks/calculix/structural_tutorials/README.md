# CalculiX 기준: 구조 해석 툴의 기본 예제와 확인용 예제

예제의 목록과 비교 결과는 `docs/structural-tutorials.md`에 있다.

- `run_references.py`: 예제마다 형상과 격자 (Gmsh), CalculiX 입력, 결과 읽기.
- `ccx_model.py`: 입력 파일을 쓰고 결과를 읽는 공통 코드. 요소는 C3D10 (2차 사면체)이다. 소성 예제는 C3D20R (육면체)과 하중 단계 0.01을 쓴다. `beam_over_cylinder`는 보가 C3D20R이고 큰 변형과 표면 대 표면 접촉을 쓴다 (약 3분).
- `frame_model.py`: 막대로만 된 뼈대의 입력 (트러스 T3D2, 보 B32R). CalculiX는 둥근 보를 꼭짓점 8개의 요소로 펼쳐서 단면이 1 % 작다.
- `shell_model.py`: 사각형 격자로 나눈 껍질의 입력 (S8R, S8), 쌓은 층, 한쪽으로만 버티는 재료, 껍질끼리의 접촉. `wrinkled_sheet`는 약 4분, `crossed_tubes`는 약 2분 걸린다.
- `references.toml`: 기준값 (SI 단위). `change`는 요소를 1.6배 크게 했을 때 값이 바뀐 비율이다. 이 값이 크면 기준 자체가 덜 정확하다.

## 실행

1. `apt-get install calculix-ccx` (2.21), `pip install gmsh numpy`
2. `python3 run_references.py` (모두) 또는 `python3 run_references.py nafems_le1 box_static` (이름을 적은 것만). 결과는 화면에 나온다. 맞으면 `references.toml`에 옮긴다.
3. `python3 run_references.py --shapes`는 `examples/structural_tutorials/shapes/`의 STEP 파일만 다시 만든다.
4. `python3 run_heat_references.py > heat_references.toml`은 열전도 예제의 온도를 만든다.
5. `python3 run_cavity_references.py > cavity_references.toml`은 면끼리 복사열을 주고받는 예제의 온도를 만든다 (약 2분).

형상과 하중은 FreeCAD의 `Mod/Fem/femexamples`, CalculiX 2.11 설명서 5장, NAFEMS 표준 문제의 숫자를 읽고 새로 썼다. 원본 파일은 넣지 않았다.
