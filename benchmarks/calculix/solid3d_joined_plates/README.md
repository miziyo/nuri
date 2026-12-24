# CalculiX 기준: 두 재질을 붙인 판을 당긴 채 흔들기 (103i 벤치마크 V6, V8)

- 형상 (`plate.geo`): 구멍 뚫린 강철판 (`examples/step/plate_hole.step`과 같은 치수)의 x = 0.05 면에 두께 10 mm, 길이 30 mm인 알루미늄 토막을 이었다. 두 격자는 이은 면의 절점을 함께 쓴다.
- 재료: 강철 E = 200 GPa, ν = 0.3, 7800 kg/m³. 알루미늄 E = 70 GPa, ν = 0.33, 2700 kg/m³.
- 조건: x = −0.05 면을 고정한다. x = 0.08 면을 x 방향 18 kN으로 일정하게 당기고, z 방향 50 N (크기)으로 흔든다. 감쇠비 0.02, 모드 40개.
- V6은 당긴 응력이 강성을 바꾸는 효과를 두 툴 모두 넣지 않는다. 응력을 합치는 방법을 비교하는 기준이고, 실제 판의 값은 아니다.
- V8은 그 효과를 넣는다 (`--load-stress`). 정적 해석 (작은 변형) 뒤에 `*STEP, PERTURBATION`으로 고유 진동수와 응답을 구한다.
- 도구: Gmsh, CalculiX 2.24 (conda-forge).

## 실행

```
gmsh plate.geo -setnumber h 0.0012 -3 -format inp -o mesh.inp
python3 make_inp.py mesh.inp modes.inp && ccx modes          # 첫 고유 진동수
python3 make_inp.py mesh.inp shake.inp 617.2 && ccx shake    # 그 진동수로 흔들기
python3 ../solid3d_harmonic/read_combined_stress.py shake.frd

# V8: 두 줄에 모두 --load-stress를 더한다. h = 1.2 mm의 첫 고유 진동수는 652.785 Hz다.
python3 make_inp.py mesh.inp shake.inp 652.785 --load-stress && ccx shake
```

## V6의 결과 (구멍의 가장자리 (−0.0206, 0.0130, ±0.005), 고정한 면에서 0.01 m 안은 뺌)

| 값 | h = 2 mm | h = 1.2 mm (기준) | Nuri 자동 | Nuri h = 3.3 mm |
|---|---|---|---|---|
| 첫 고유 진동수 (Hz) | 618.0 | 617.2 | 617.35 | 616.97 |
| 흔들리는 응력의 최대 (MPa) | 271.77 | 273.52 | 286.27 | 281.44 |
| 일정한 응력과 합친 최대 (MPa) | 365.86 | 367.34 | 383.58 | 378.73 |
| 피로에 해로운 응력, 평균 응력 민감도 0.2 (MPa) | 290.47 | 292.29 | 305.89 | 300.62 |

## V8의 결과 (당긴 응력을 강성에 넣음)

| 값 | h = 2 mm | h = 1.2 mm (기준) |
|---|---|---|
| 첫 고유 진동수 (Hz) | 653.68 | 652.79 |
| 흔들리는 응력의 최대 (MPa) | 239.73 | 241.15 |
| 일정한 응력과 합친 최대 (MPa) | 333.55 | 334.97 |
| 피로에 해로운 응력, 평균 응력 민감도 0.2 (MPa) | 258.28 | 259.92 |
