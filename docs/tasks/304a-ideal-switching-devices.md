# 304a Electrical 이상 스위칭 반도체

켜짐 (저항 R_on과 순방향 전압 V_f)과 꺼짐 (컨덕턴스 G_off) 두 모드만 있는 반도체 6개다. 게이트 G는 입력 신호 [V]다.

| Simscape 블록 | Nuri | 켜짐 조건 | 꺼짐 조건 |
|---|---|---|---|
| Ideal Semiconductor Switch, MOSFET (Ideal, Switching) | `IdealSemiconductorSwitch`, `IdealMOSFET` (`SwitchingDevice` :switch) | G > V_th | G ≤ V_th |
| IGBT (Ideal, Switching) | `IdealIGBT` (:igbt) | G > V_th, v > V_f | G ≤ V_th 또는 i ≤ 0 |
| GTO | `GTO` (:gto) | G > V_th, v > V_f | G < V_off, 또는 i < I_latch |
| Thyristor (Piecewise Linear) | `PiecewiseLinearThyristor` (:thyristor) | G > V_th, v > V_f | i < I_latch |
| Half-Bridge (Ideal, Switching) | `HalfBridge` (위·아래 `DeviceWithDiode`, 포트 +, −, ~) | 위 G₁, 아래 G₂ | |

i = (v − V_f)/R_on이다. I_latch는 G > V_th이면 0이고, 아니면 I_hold다.

## 식의 출처

Simscape Electrical 문서 설명. 블록 원본은 암호화되어 있다. 게이트가 있을 때 유지 전류를 요구하지 않는 규칙은
물리 소자의 동작에서 정했다 (I_hold가 부하 전류보다 클 때 켜짐·꺼짐이 무한히 반복되는 것을 막는다). Simscape 결과로 확인한다.

## 시험 모델 (`benchmarks/lib_electrical/switching_devices_fixtures.jl`)

- D1: 100 V 50 Hz → 사이리스터 (게이트 5 V) → 10 Ω.
- D2: 50 V 직류 → 소자 → 5 Ω을 세 벌 (Ideal Semiconductor Switch, MOSFET, IGBT). 게이트 10 sin(2π 200 t).
- D3: 100 V 50 Hz → GTO → 10 Ω. 게이트 2 sin(2π 100 t). 게이트로 끄는 경로를 지난다.
- D4: 100 V 직류 하프 브리지, 중간점 → 10 Ω. 게이트 ±10 sin(2π 100 t).

기준해는 모드별 절점 식이다. 모드는 1 µs 격자로 원천과 게이트를 훑어 정한다.

## 합격 기준

- DOPRI5와 BDF (rtol 1e-10)의 결과가 기준해와 상대 오차 1e-12 안에 든다.
- 모드 바뀜 수가 D1 4, D2 12, D3 4, D4 8이다.
