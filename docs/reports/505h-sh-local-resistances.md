# 505h 결과: Hydraulics (SH) 국부 저항 6종

명세는 [docs/tasks/505h-sh-local-resistances.md](../tasks/505h-sh-local-resistances.md).
비교 자료는 PC Simscape 탐침 기록 (benchmarks/data/simscape_lib_fluid_systems_sh_*.csv)이다.
유체는 Custom Hydraulic Fluid 기본값 (ρ 850 kg/m³, ν 18e-6 m²/s, E 0.8e9 Pa, α 0.005)이다.

| 기록 | 변형 | 비교 값 | 상대 최대 차이 |
|---|---|---|---|
| elbow | 45 | 압력 강제 유량 | 3.7e-14 |
| gradual_area_change | 17 | 압력 강제 유량 | 1.9e-14 |
| local_resistance | 5 | 압력 강제 유량 | 1.5e-14 |
| sudden_area_change | 5 | 압력 강제 유량 | 3.9e-14 |
| t_junction | 5 (경로 3개씩) | 압력 강제 유량 | 5.1e-16 |
| *_table (3 블록) | 6씩 | 유량 강제 Δp | 1.4e-15 |
| pipe_bend | 52 | 관 Δp / 굽힘 유량 | 2.2e-11 / 9.1e-11 |
| pipe_bend_compressible | 1 | 체적 탄성 E(p) | 1.9e-13 |
| pipe_bend_compressible | 1 | 회로망 시뮬레이션 p_A (최대 4.4e4 Pa) | 2.6e-5 Pa |

압력비 방식 비교에서는 평균 절대 압력이 음인 줄 ((p_A + p_B)/2 + p_atm < 0)을 뺐다. 물리적으로 없는 상태다.
Pipe Bend 비교에서는 |Δp| ≤ 1 Pa 줄을 뺐다 (기록값 뺄셈 반올림).
