# CalculiX 기준: 겹쳐 붙인 판 두 장의 고유 진동수 (103c 벤치마크 V4)

- 형상: `examples/step/lap_joint.step`. 강철판 100 × 40 × 1.5 mm 두 장을 40 mm 겹쳤다. 이은 면의 절점을 함께 쓴다 (붙임).
- 재료: E = 200 GPa, ν = 0.3, 7800 kg/m³.
- 조건: z = 0 끝을 고정한다. 하중이 있으면 z = 160 mm 끝을 z 방향 200 N으로 당긴다.
- 당긴 상태는 큰 변형의 정적 해석 (`*STEP, NLGEOM`)으로 구하고, `*STEP, PERTURBATION`으로 진동수를 구한다.
- 도구: Gmsh, CalculiX 2.24 (conda-forge).

## 실행

```
gmsh joint.geo -setnumber h 1 -3 -format inp -o mesh.inp
python3 make_inp.py mesh.inp free.inp && ccx free
python3 make_inp.py mesh.inp pulled.inp 200 && ccx pulled
```

## 결과 (Hz)

| 조건 | 요소 (mm) | 1 | 2 | 3 | 4 | 5 | 6 |
|---|---|---|---|---|---|---|---|
| 하중 없음 | 1.5 | 48.403 | 353.33 | 418.26 | 865.65 | 1157.39 | 1314.20 |
| 하중 없음 | 1.0 (기준) | 48.385 | 353.09 | 417.40 | 865.22 | 1156.95 | 1311.81 |
| 200 N | 1.5 | 61.951 | 370.26 | 419.82 | 883.93 | 1162.76 | 1312.97 |
| 200 N | 1.0 (기준) | 61.936 | 370.02 | 418.96 | 883.50 | 1162.39 | 1310.52 |
