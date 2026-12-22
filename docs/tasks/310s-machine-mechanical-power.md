# 310s Machine Mechanical Power

| Simscape 블록 | Nuri | 포트 |
|---|---|---|
| Machine Mechanical Power | `MachineMechanicalPower` | 입력 Pm 또는 pu, R, C |

## 식 출처

MathWorks 문서 (machinemechanicalpower). ee_lib 원본은 암호화되어 있다.

## 식

- ω_base = 2π F_rated/N, T_base = S_rated/ω_base, D_base = T_base/ω_base.
- J = 2 H S_rated/ω_base² 또는 실제 J. D = D_pu D_base 또는 SI D.
- T_m = s P/ω, 크기는 T_pk = 비 × T_base로 자른다. s = +1 발전기, −1 전동기.
- J dω/dt = T_m − D ω + τ (τ는 축 토크).

## 시험 모델 (`benchmarks/lib_electrical/machine_mechanical_power_fixtures.jl`)

블록 + 토크 센서 + 부하 감쇠기 + 회전 운동 센서. G1 발전기·SI·H, M1 전동기·pu·실제 J·SI D, L1 최대 토크 제한.

## 합격 기준

- DOPRI5와 BDF (rtol 1e-10)가 따로 쓴 기준해와 상대 오차 7e-9 안.
- 케이스 파일 type `machine_mechanical_power`.
