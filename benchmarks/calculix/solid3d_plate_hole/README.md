# CalculiX 기준: 구멍 뚫린 판 당기기 (벤치마크 S9)

- 형상: `examples/step/plate_hole.step`과 같다. 판 0.1 × 0.06 × 0.01 m (중심 원점), 구멍 중심 (−0.02, 0.005), 반지름 0.008 m.
- 재료: E = 200 GPa, ν = 0.3.
- 고정: x = −0.05 면의 u_x, y = −0.03 면의 u_y, z = −0.005 면의 u_z. 하중: x = 0.05 면을 100 MPa로 당긴다.
- 도구: Gmsh, CalculiX (conda-forge `gmsh`, `calculix`), C3D10 2차 사면체. 응력은 절점 평균값이다.

## 실행

1. `gmsh plate.geo -setnumber h 0.0008 -3 -format inp -o plate.inp` (구멍 벽 요소 크기 h/2)
2. `python3 make_inp.py plate.inp pull.inp`
3. `ccx pull`
4. `python3 read_result.py pull.frd`

## 결과

| 값 | h = 1.2 mm | h = 0.8 mm |
|---|---|---|
| 최대 von Mises 응력 (구멍 벽, 위쪽 가장자리) | 319.81 MPa | 319.95 MPa |
| (0.05, 0.03, 0.005)의 u_x | 5.53250e-5 m | 5.53255e-5 m |
| (0.05, 0.03, 0.005)의 u_y | −9.04202e-6 m | −9.04196e-6 m |
| (0.05, 0.03, 0.005)의 u_z | −1.49792e-6 m | −1.49804e-6 m |
| 구멍 벽 90°, z = 0의 σ_xx | 336.0 MPa | 334.9 MPa |
| 구멍 벽 270°, z = 0의 σ_xx | 322.6 MPa | 322.5 MPa |
