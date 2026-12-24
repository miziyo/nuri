# CalculiX 기준: 바닥이 불규칙하게 흔들리는 구멍 뚫린 판 (230 벤치마크 V2)

- 형상, 격자, 재료, 고정: `../solid3d_modal/`의 `clamped.inp`와 같다.
- 바닥 가속도: 방향 (0, 0.6, 0.8), 20~6000 Hz에서 세기 1 (m/s²)²/Hz. 감쇠비 0.02 (`*MODAL DAMPING`), 모드 40개.
- 도구: CalculiX 2.24 (conda-forge `calculix`), `*FREQUENCY, STORAGE=YES` 뒤에 `*STEADY STATE DYNAMICS`. 진동수마다의 응답에 세기를 곱해 적분한다.

## 실행

1. `../solid3d_modal/README.md`대로 `clamped.inp`를 만든다.
2. `python3 make_inp.py clamped.inp random.inp`
3. `ccx random` (h = 1.2 mm의 결과 파일은 약 2 GB다.)
4. `python3 read_random.py random`

## 결과

| 값 | h = 2 mm | h = 1.2 mm (기준) |
|---|---|---|
| 끝 가운데의 1σ 변위 (x, y, z) | 5.6546e-9, 5.6233e-7, 8.8482e-6 m | 6.6952e-9, 5.6284e-7, 8.8700e-6 m |
| 구멍 가장자리의 1σ von Mises 응력 | 3.7701 MPa | 3.7928 MPa |
| 그 자리 | (−0.0207, 0.0130, ±0.005) | (−0.0206, 0.0130, −0.005) |
| 1초의 봉우리 수 | 2739 | 2728 |

고정한 면의 가장자리는 이론 응력이 무한대라 뺐다. 구멍 표면의 절점만 본다.
