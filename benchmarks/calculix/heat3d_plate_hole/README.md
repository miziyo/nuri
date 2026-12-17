# CalculiX 기준: 구멍 뚫린 판의 정상 열전도 (벤치마크 H4)

- 형상: 판 0.1 × 0.06 × 0.01 m (중심 원점), 원통 구멍 중심 (−0.02, 0.005), 반지름 0.008 m.
- 물성: k = 200 W/mK. 구멍 벽 T = 400 K. 위아래 면 (z = ±0.005) 대류 h = 200 W/m²K, T∞ = 300 K. 옆면 단열.
- 도구: Gmsh (conda-forge), CalculiX 2.24 (conda-forge `calculix`), C3D10 2차 사면체, `SecondOrderLinear = 0` (중간 절점을 원 위에 둠).

## 실행

1. `gmsh plate.geo -3 -format inp -o plate.inp` (`Mesh.CharacteristicLengthMax`를 0.0016, 0.0012로 바꿔 두 번).
2. `python3 make_inp.py plate.inp heat.inp` (구멍 절점 Dirichlet, 위아래 면 `*FILM`, 측정점 절점 집합).
3. `ccx heat`. `heat.dat`의 측정점 온도를 읽는다.

## 결과 (K)

| 측정점 (m) | 1.6 mm 격자 | 1.2 mm 격자 |
|---|---|---|
| (0.03, 0, 0) | 366.3494 | 366.3493 |
| (0, 0.02, 0) | 381.5496 | 381.5493 |
| (0.04, −0.02, 0.004) | 363.8921 | 363.8920 |
| (−0.02, −0.02, −0.004) | 384.6071 | 384.6070 |

측정점은 Gmsh `Point{…} In Volume`으로 격자 절점에 넣었다.
