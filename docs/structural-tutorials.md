# 구조 해석 툴의 기본 예제를 Nuri로 풀기 (2026-12-24)

- **목표:** 다른 구조 해석 툴의 기본 예제를 Nuri가 모두 풀 수 있어야 한다. 고체의 열전도, 진동, 접촉도 넣는다.
- 예제의 출처는 세 곳이다.
  - FreeCAD FEM의 예제 파일 (`Mod/Fem/femexamples`). FreeCAD가 CalculiX, Elmer, Z88로 푸는 예제다.
  - CalculiX 2.11 설명서 5장의 간단한 예제.
  - NAFEMS의 표준 문제 (LE1, LE10, LE11, FV32, FV52, T2, T3, T4). 상용 툴의 검증 설명서가 함께 쓴다.
- 기본에서 뺀 것: 전기와 자기, 유동 (다른 표가 맡음), 격자 만들기 예제, 1D 유체 회로. CalculiX 설명서 5.5~5.12 (물의 침투, 축전기, 유동)도 뺐다.
- **"맞음"은 실제로 풀어 가는 CalculiX와 비교하고 벤치마크로 남긴 것만 적는다.** 허용 차이는 예제마다 다르며, 가장 큰 것은 5.5 %다.

| 상태 | 예제 수 |
|---|---|
| 맞음 | 64 (구조 케이스 47개, 열전도 케이스 7개) |
| 안 됨 (기능이 빠짐) | 0 |

`crossed_tubes` 하나는 힘을 원본의 10분의 1로 줄여 비교했다. 까닭은 아래에 적었다.

어느 예제가 "기본"인지는 이 표를 만든 AI가 정했다.

## 맞음

- 케이스: `examples/structural_tutorials/`. 형상 파일: 그 아래 `shapes/`.
- 벤치마크: `benchmarks/bench_solid3d_tutorials.jl` (빠른 37개, 9분), `benchmarks/long_structural_tutorials.jl` (나머지 10개와 아래의 확인용 1개).
- 기준: CalculiX 2.21, 2차 사면체. 소성 예제는 육면체 (`benchmarks/calculix/structural_tutorials/`).
- "차이"는 비교한 값 가운데 가장 큰 차이다. 점의 변위와 응력은 그 예제의 가장 큰 값에 견준다. 진동수와 좌굴 계수는 자기 값에 견준다.
- 원본이 껍질이나 보 요소를 쓰는 예제도 입체로 풀었다. CalculiX의 기준도 입체다. 표에 "막대"나 "껍질"이라고 적은 케이스는 막대나 껍질 요소 (`thin3d_static`)로 푼다.

| 케이스 | 예제 | 내용 | 차이 |
|---|---|---|---|
| `box_static` | FreeCAD `boxanalysis_static` | 상자를 두 방향으로 누름 | 0.18 % |
| `box_frequency` | `boxanalysis_frequency` | 고정이 없는 상자의 진동 | 0.09 % |
| `cantilever_face_load` | `ccx_cantilever_faceload`, `ccx_cantilever_ele_*` 8개, CalculiX 5.1 | 외팔보, 끝 면의 힘 | 0.21 % |
| `cantilever_node_load` | `ccx_cantilever_nodeload` | 꼭짓점 네 곳의 힘 | 0.25 % |
| `cantilever_prescribed` | `ccx_cantilever_prescribeddisplacement` | 끝 면의 변위를 정함 | 0.24 % |
| `cantilever_circle` | `ccx_cantilever_beam_circle` | 둥근 단면 | 0.19 % |
| `cantilever_pipe` | `ccx_cantilever_beam_pipe` | 관 단면 | 0.11 % |
| `cantilever_rectangle` | `ccx_cantilever_beam_rect` | 네모 단면 | 0.04 % |
| `selfweight_cantilever` | `constraint_selfweight_cantilever` | 자기 무게 | 0.05 % |
| `flexural_buckling` | `ccx_buckling_flexuralbuckling` | 기둥의 좌굴 | 0.23 % |
| `plate_buckling` | `buckling_platebuckling` | 얇은 판의 좌굴 | 0.35 % |
| `lateral_torsional_buckling` | `buckling_lateraltorsionalbuckling` | I 단면 보가 옆으로 넘어지는 좌굴 | **4.6 %** |
| `beam_frequency` | `frequency_beamsimple` | 두 모서리를 받친 보의 진동 | 2.1 % (기준도 격자에 따라 2.3 % 바뀜) |
| `clamped_beam_frequency` | `elmer_nonguitutorial01_eigenvalue_of_elastic_beam` | 양 끝을 고정한 보의 진동 | 0.34 % |
| `rotating_disc` | `ccx_disc_cyclic_symm_centrif` | 도는 원판, 45도 조각 | 0.58 % |
| `rotating_ring` | `constraint_centrif` | 가로대가 있는 도는 링 | **3.2 %** |
| `pipe_pressure` | `ccx_pipe_pressure_2D` | 안쪽 압력을 받는 관 | 0.82 % |
| `plate_with_hole` | `ccx_plane_stress_plate` | 구멍 난 판 | 0.85 % |
| `shaft_with_shoulder` | `ccx_axisymm_shaft` | 굵기가 바뀌는 축 | **3.9 %** (기준은 격자에 따라 1.8 % 바뀜) |
| `ellipse_torsion` | `ccx_rigid_body` | 타원 막대의 비틀림 | 0.39 % |
| `tube_torque` | `constraint_transform_torque` | 원둘레 방향의 힘 | 0.21 % |
| `hinged_beam_pressure` | `constraint_transform_beam_hinged` | 핀으로 잡은 보 | 0.08 % |
| `cone_edge_force` | `constraint_tie` | 얇은 원뿔 껍질 | 0.88 % |
| `square_tube_twist` | `square_pipe_end_twisted_edgeforces`, `…_nodeforces` | 네모 관의 비틀림 | 1.3 % |
| `two_material_rod` | `material_multiple_tensionrod_twoboxes` | 두 재료 | 0.59 % |
| `section_print` | `constraint_section_print` | 비스듬한 단면에 걸리는 힘 | 1.5 % (CalculiX의 오차. 평형으로 구한 정확한 힘과는 0.01 % 안) |
| `notched_angle_bend` | `gmsh_adaptive` | 안쪽 모서리를 파낸 ㄱ자 부품 | 0.28 % |
| `thin_plate_pull` | `mystran_plate` | 두께 0.3 mm 판의 변 여섯 자리를 당김 | 0.12 % |
| `five_material_beam` | `material_multiple_bendingbeam_fiveboxes`, `…_fivefaces` | 다섯 조각, 세 재료 | 0.38 % |
| `bent_rod_squeeze` | `equation_deformation_spring_elmer` | U자 막대를 누름 | 1.8 % |
| `loaded_beam_frequency` | CalculiX 5.2 | 누른 기둥의 진동 | 0.47 % |
| `rotor` | CalculiX 5.3 | 원판이 달린 긴 축이 임계 속도 가까이로 돌 때의 진동 | 0.31 % (요소 0.7 mm. 0.5 mm는 0.06 %) |
| `nafems_le1` | NAFEMS LE1 | 타원 판의 응력 | 1.4 % (목표 92.7 MPa, Nuri 93.9 MPa) |
| `nafems_le10` | NAFEMS LE10 | 두꺼운 판의 응력 | 1.4 % (목표 −5.38 MPa, Nuri −5.48 MPa) |
| `nafems_le11` | NAFEMS LE11 | 원통, 원뿔, 공을 이은 껍데기의 열응력 | 0.85 % (목표 −105 MPa, Nuri −106.2 MPa. 요소 50 mm는 −105.9 MPa) |
| `nafems_fv32` | NAFEMS FV32 | 사다리꼴 막판의 진동 | 0.03 % |
| `nafems_fv52` | NAFEMS FV52 | 두꺼운 판의 진동 | 0.76 % |
| `thermomech_bimetal` | FreeCAD `thermomech_bimetal` | 구리와 인바를 붙인 띠를 데움. 온도는 `thermomech_bimetal_heat`가 푼다 | 0.06 % (끝의 처짐 5.698 mm) |
| `plastic_plate_with_hole` | FreeCAD `material_nl_platewithhole` | 구멍 난 강판을 당겨 구멍 둘레가 항복함 | 변위 1.2 %, 응력 2.8 % (요소 10 mm). 요소 5 mm는 0.75 %, 1.7 % |
| `half_cylinder_and_box` | FreeCAD `constraint_contact_solid_solid` | 떨어져 있는 반원기둥과 상자의 접촉 | 0.32 % |
| `crane_truss` | FreeCAD `truss_3d_cs_circle_ele_seg2`, `…_seg3` | 핀으로 이은 막대 54개의 크레인. 막대 | 6e-5 % (가장 큰 처짐 8.190 mm, Z88의 값 8.19 mm) |
| `crane_frame` | 위와 같은 예제의 보 요소 | 같은 크레인을 굳게 이음. 막대 | 1.1 % (CalculiX의 둥근 보 요소가 1 % 가늘다. 네모 단면은 0.07 %) |
| `slender_beams` | CalculiX 5.13 | 네모와 둥근 단면의 가는 외팔보. 막대 | 0.15 % (기준은 입체. 처짐 2.501 mm, 4.245 mm, 설명서의 이론값 2.50, 4.24) |
| `rc_wall_2d` | FreeCAD `rc_wall_2d` | 콘크리트 벽과 필요한 철근의 비율. 껍질 | 0.05 % (철근의 식은 FreeCAD와 같은 값) |
| `rc_cantilever` | CalculiX 5.14 | 자기 무게를 버티는 철근 콘크리트 보. 콘크리트는 밀 때만 버틴다. 껍질 | **5.1 %** (금 간 단면의 이론과는 0.2 %) |
| `wrinkled_sheet` | CalculiX 5.15 | 옆으로 민 얇은 막의 주름. 껍질 | 1.6 % (기준도 격자에 따라 3.6 % 바뀜) |
| `crossed_tubes` | `constraint_contact_shell_shell` | 엇갈린 얇은 관 두 개의 접촉. 껍질 | 0.34 % (500 N. 원본은 5000 N) |

확인용 케이스 `beam_over_cylinder`는 다른 툴의 예제가 아니라서 위의 수에 넣지 않았다. 외팔보가 휘어서 원기둥 위로 감긴다. CalculiX와의 차이는 처짐 0.02 %, 응력 0.32 %다.

열전도 (`benchmarks/bench_heat3d_tutorials.jl`, 기준은 CalculiX DC3D8 육면체 격자, `run_heat_references.py`, `run_cavity_references.py`). 차이는 경계에 준 온도의 범위에 견준다.

| 케이스 | 예제 | 내용 | 차이 |
|---|---|---|---|
| `radiating_rod` | FreeCAD `ccx_radiation_benchmark`, NAFEMS T2 | 끝에서 주위로 복사하는 막대 | 1e-5 %보다 작음 (927.004 K, 목표 927.0 K) |
| `heat_cube` | FreeCAD `equation_flux_elmer`의 온도 부분 | 두 면의 온도가 다른 상자 | 1e-5 %보다 작음 |
| `nafems_t3` | NAFEMS T3 | 한 면의 온도가 사인으로 변하는 벽 | 0.12 % (Nuri 36.72 °C, 목표 36.60 °C) |
| `nafems_t4` | NAFEMS T4 | 두 면이 공기로 식는 단면 | 0.001 % (18.25 °C, 목표 18.3 °C) |
| `cavity_radiation_plates` | FreeCAD `ccx_cavity_radiation` | 마주 본 두 판이 주고받는 복사열 | 1e-5 %보다 작음 (열 6.865 W/m², 이론과 5자리까지 같음) |
| `furnace_steady` | CalculiX 5.4 | 안쪽 면이 복사열을 주고받는 가열로, 정상 상태 | 0.11 % (0.8 K. 기준도 격자에 따라 0.5 K 바뀜) |
| `furnace_heating` | CalculiX 5.4 | 같은 가열로, 바닥을 1000 K로 올리고 200 s 뒤 | 0.15 % (1.0 K) |

원본의 설명과 다른 것:

- `thermomech_bimetal`: FreeCAD 파일에 적힌 7.15 mm는 옛 설정의 값이다. 지금의 입력 파일을 CalculiX로 풀면 5.70 mm다.
- `half_cylinder_and_box`: 접촉 예제지만 두 부품이 닿지 않는다. 틈은 12 mm이고 변위는 0.02 mm다. 공식 입력을 CalculiX로 풀어도 같다. 그래서 크게 움직이는 접촉은 `beam_over_cylinder`로 따로 확인했다.

원본과 다르게 푼 것:

- `cavity_radiation_plates`: 원본은 5e6 s까지 푸는 비정상 해석이다. 그때는 온도가 더 변하지 않으므로 정상 해석으로 푼다.
- `furnace_steady`, `furnace_heating`: 원본은 껍데기 요소이고 천장 위로 공기가 흐른다 (0.001 kg/s, 들어올 때 300 K). 여기서는 두께 10 mm의 덩어리이고 공기는 300 K로 멈춰 있다. 기준도 같은 조건으로 다시 만들었다. 흐르면서 데워지는 공기는 아직 넣지 못한다.
- `cone_edge_force`: 원본은 1도 틈을 붙임 (tie)으로 잇는다. 여기서는 이어진 원뿔이다. 한 부품 안의 붙임은 아직 안 된다.
- `rotating_ring`: 원본은 밀도가 다른 링 두 개다. 여기서는 하나만 푼다.
- `loaded_beam_frequency`: 원본의 힘 (1011.3 N)은 좌굴 하중 (1008 N)을 조금 넘는다. 여기서는 절반을 쓴다.
- `rotating_disc`: 원본은 주기 대칭이다. 여기서는 자른 두 면을 법선 방향으로 잡는다. 이 하중에서는 답이 같다.
- `rotor`: 원본은 끝면의 가운데 원 위 절점만 고정한다. 여기서는 끝면 전체를 고정하고, 기준도 그렇게 바꿔 풀었다. 첫 모드가 거의 0 Hz라서 차이는 도는 빠르기 (2796 Hz)에 견준다.
- `section_print`: 원본의 `.inp`는 단면 양쪽의 요소를 모두 넣어서 힘이 0으로 나온다. 기준은 고정한 쪽의 요소만 넣어 다시 만들었다.
- `notched_angle_bend`: 원본은 앞의 해의 응력을 보고 Gmsh의 요소 크기를 바꾸는 예제다. 여기서는 정한 점의 값을 비교한다. Nuri에서 응력에 따라 요소를 나누려면 `[mesh] stress_refinement = true`를 쓴다. 이 부품에서 요소 3 mm로 시작하면 두 번 나누고 멈춘다. 고정 면의 모서리는 이론 응력이 무한대라서 최대 응력에서 뺀다.
- `thin_plate_pull`: 원본은 1차 껍질 요소다. 여기서는 입체이고 힘을 두께에 고르게 나눈다.
- `crane_frame`: 원본의 보 요소는 이음매를 굳게 잇는다. `crane_truss`는 핀으로 잇는다. Z88은 핀으로 푼다.
- `crossed_tubes`: 원본의 힘 5000 N이면 두께 0.5 mm의 관이 120 mm 밀린다. 원본도 작은 변형으로 풀어서 이 값은 실제와 거리가 멀다. Nuri는 닿을 자리를 변형 전의 모양에서 찾고 CalculiX는 움직인 모양에서 찾아서, 5000 N에서는 104 mm와 124 mm로 갈린다. 그래서 500 N으로 비교한다.
- `rc_cantilever`, `wrinkled_sheet`: CalculiX의 한쪽으로만 버티는 재료에는 푸아송 효과가 없다. 그래서 케이스의 푸아송 비를 0으로 두었다. 원본은 큰 변형을 켜지만, 처짐이 길이의 0.3 %라서 답이 거의 같다.
- `nafems_le11`: 치수는 공개된 두 검증 설명서 (FEATool, Ansys)에서 읽어 견줬다. 가는 CalculiX의 값은 −105.3 MPa다.
- `nafems_fv52`: NAFEMS의 목표 45.897 Hz는 거친 격자의 값이다. 아래 모서리를 선으로 받치면 격자를 나눌수록 진동수가 낮아진다. 가는 CalculiX는 43.05 Hz, Nuri는 43.16 Hz다.

## 안 됨 (기능이 빠짐)

없음. 그 밖에 하지 않은 것 (껍질의 큰 변형, 진동, 좌굴 등)은 `reports/197j-shells.md`에 있다.

## 기준 자료 다시 만들기

`benchmarks/calculix/structural_tutorials/README.md`를 본다.
