# CalculiX 기준: 열로 휘는 두 겹의 띠 (작업 222)

- 형상: `examples/step/two_layer_strip.step`. 100 × 10 × 2 mm 두 장을 겹쳤다. 아래는 강, 위는 알루미늄이다. 이은 면의 절점을 함께 쓴다 (붙임).
- 재료: 강 E = 210 GPa, ν = 0.3, α = 12e-6 1/K, k = 53.3 W/m·K. 알루미늄 E = 68.9 GPa, ν = 0.33, α = 23.6e-6 1/K, k = 167 W/m·K.
- 온도: 위 면 120 °C, 아래 면은 20 °C의 물 (1000 W/m²K)이 식힌다. 맞닿은 면의 열전달 계수는 5000 W/m²K다. 온도는 직렬 열저항의 식으로 정한다.
- 조건: x = 0 끝을 고정한다. 20 °C에서 응력이 없다. 작은 변형이다.
- 맞닿은 면의 온도 차이 (16.0 °C)는 알루미늄의 기준 온도 (`*EXPANSION, ZERO`)를 그만큼 낮춰서 넣는다.
- 도구: Gmsh, CalculiX 2.24 (conda-forge).

## 실행

```
gmsh strip.geo -setnumber h 0.7 -3 -format inp -o mesh.inp
python3 make_inp.py mesh.inp strip.inp && ccx strip
```

## 결과

| 요소 (mm) | 끝 (100, 5, 4)의 x 변위 (mm) | 끝의 z 변위 (mm) |
|---|---|---|
| 1.0 | 0.25482 | −2.4496 |
| 0.7 (기준) | 0.25476 | −2.4486 |
