# CalculiX 기준: 한쪽을 고정한 계단 모양 판 당기기 (벤치마크 S11)

- 형상: `examples/step/stepped_plate.step`과 같다. 넓은 부분 60 × 60 mm (x < 0), 좁은 부분 60 × 30 mm (x > 0), 두께 10 mm. 구멍 중심 (−0.03, 0.005), 반지름 0.008 m.
- 폭이 바뀌는 오목한 모서리 (x = 0, y = ±0.015)에는 둥글기가 없다. 이론 응력이 무한대다.
- 재료: E = 200 GPa, ν = 0.3.
- 고정: x = −0.06 면의 세 변위 모두. 하중: x = 0.06 면을 100 MPa로 당긴다.
- 도구: Gmsh, CalculiX (conda-forge `gmsh`, `calculix`), C3D10 2차 사면체. 응력은 절점 평균값이다.

## 실행

1. `gmsh plate.geo -setnumber h 0.0009 -3 -format inp -o plate.inp` (구멍 벽과 모서리의 요소 크기 h/2)
2. `python3 make_inp.py plate.inp pull.inp`
3. `ccx pull`
4. `python3 read_result.py pull.frd`

STEP 파일 만들기: `gmsh plate.geo -setnumber scale 1000 -0 -o stepped_plate.step`

## 결과

| 값 | h = 1.2 mm | h = 0.9 mm |
|---|---|---|
| 구멍 벽의 최대 von Mises 응력 (아래쪽, 두께 가운데 근처) | 213.87 MPa | 214.42 MPa |
| 오목한 모서리의 최대 응력 (요소를 줄이면 계속 커진다) | 435 MPa | 504 MPa |
| 모서리와 고정 면에서 6 mm 밖, 구멍 근처 제외 | 118.7 MPa | 118.5 MPa |
| (0.06, 0.015, 0.005)의 u_x | 5.4129e-5 m | 5.4145e-5 m |
