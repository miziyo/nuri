# 045 검수: 띠 폭 비교 (문제 기록 2.1)

`cone_clutch.jl`의 `band = 1e-12 * gap`을 잠시 `band = parse(Float64, get(ENV, "CONE_BAND", "1e-12")) * gap`로 바꾸고 잰 기록이다 (검수 뒤 되돌림).

- `band_scan.jl`: cone K3, K4 DOPRI5 rtol 1e-11, 1e-13의 scd. 1e-12 gap 11.00/11.39, 1e-13 gap 11.99/12.35, 1e-14 gap 12.92/13.14, 0 13.84/13.04 (rtol 1e-13).
- `band_where.jl`: 오차가 있는 출력. 띠 1e-12 gap이면 cone 위치 X만 1e-11 (절대 약 3e-14 m), ω는 1e-13 아래.
- `band_refcheck_<ε>.log`: `prototypes/046-synchronizer/reference_check.jl` (DOPRI5 rtol 1e-12 대 1e-13, Simscape). 1e-14 gap이면 SY3 0.857, DS3 1.71.
- `band_measure_<ε>.log`: `prototypes/046-synchronizer/measure.jl`. 1e-13 gap과 1e-14 gap 모두 SY4 BDF rtol 1e-6이 "inconsistent dependent states" (1e-12 gap은 1.8e-5).
