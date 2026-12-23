# CalculiX 기준: 구멍 뚫린 판의 고유 진동수 (벤치마크 V3)

- 형상과 격자: `../solid3d_plate_hole/plate.geo` (`examples/step/plate_hole.step`과 같은 판).
- 재료: E = 200 GPa, ν = 0.3, 밀도 7800 kg/m³.
- 고정: x = −0.05 면의 세 방향 (`free`는 고정 없음). 하중: x = 0.05 면을 ±100 MPa로 당기거나 누른다.
- 도구: Gmsh, CalculiX (conda-forge `gmsh`, `calculix`), C3D10 2차 사면체. 하중이 있으면 NLGEOM 정적 해석 뒤에 `*STEP, PERTURBATION`으로 구한다.
- 하중은 절점 힘 (`*CLOAD`)으로 준다. 압력 (`*DLOAD`)은 면을 따라 방향이 돌아서 다른 문제가 된다. 당긴 판의 첫 진동수가 880 Hz가 아니라 771 Hz로 나온다.

## 실행

1. `gmsh ../solid3d_plate_hole/plate.geo -setnumber h 0.0012 -3 -format inp -o plate.inp`
2. `python3 make_inp.py plate.inp clamped.inp`, `… free.inp 0 free`, `… pulled.inp 100e6`, `… pushed.inp -100e6`
3. `ccx clamped` (진동수는 `clamped.dat`의 `CYCLES/TIME` 열)

## 결과 (Hz)

| 경우 | h | 1 | 2 | 3 | 4 | 5 | 6 |
|---|---|---|---|---|---|---|---|
| 고정 | 2 mm | 790.73 | 2730.92 | 3814.13 | 4967.78 | 9116.92 | 11773.08 |
| 고정 | 1.2 mm | 789.42 | 2719.66 | 3811.71 | 4949.60 | 9068.66 | 11768.71 |
| 자유 | 2 mm | 4814.88 | 4854.38 | 10632.83 | 12684.77 | 13097.96 | 16293.50 |
| 자유 | 1.2 mm | 4801.94 | 4850.24 | 10592.29 | 12643.58 | 13065.08 | 16223.35 |
| 100 MPa 당김 | 1.2 mm | 880.19 | 2737.67 | 3826.40 | 5052.68 | 9117.74 | 11781.07 |
| 100 MPa 누름 | 1.2 mm | 682.79 | 2701.48 | 3796.91 | 4844.01 | 9019.18 | 11756.30 |
