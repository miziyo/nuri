# CalculiX 기준: 구멍 뚫린 판의 흔들리는 응답 (벤치마크 V3)

- 형상, 격자, 재료, 고정: `../solid3d_modal/`의 `clamped.inp`와 같다.
- 하중: x = 0.05 면에 z 방향 100 N (크기). 감쇠비 0.02 (`*MODAL DAMPING`), 모드 40개.
- 도구: CalculiX (conda-forge `calculix`), `*FREQUENCY, STORAGE=YES` 뒤에 `*STEADY STATE DYNAMICS`.

## 실행

1. `../solid3d_modal/README.md`대로 `clamped.inp`를 만든다.
2. `python3 make_inp.py clamped.inp shake.inp`
3. `ccx shake`. `shake.dat`에 진동수마다 끝 가운데 절점의 실수부와 허수부가 차례로 나온다.

## 결과 (끝 가운데의 u_z, m: 실수부, 허수부)

| 진동수 (Hz) | h = 2 mm | h = 1.2 mm (기준) |
|---|---|---|
| 400 | 4.7957e-5, −1.2795e-6 | 4.8136e-5, −1.2878e-6 |
| 789 | 9.5842e-5, −8.6550e-4 | 2.4364e-5, −8.7597e-4 |
| 1500 | −1.2350e-5, −4.0549e-7 | −1.2311e-5, −4.0364e-7 |
| 2720 | −1.8561e-6, −8.0091e-8 | −1.8376e-6, −8.0342e-8 |

789 Hz의 실수부는 고유 진동수 (790.73, 789.42 Hz)의 작은 차이에 아주 민감하다.
