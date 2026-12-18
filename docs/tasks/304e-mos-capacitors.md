# 304e Electrical NMOS·PMOS Capacitor

| Simscape 블록 | Nuri | 식 |
|---|---|---|
| NMOS Capacitor | `NMOSCapacitor` (`MOSCapacitor`, p = +1) | Q_G = −(Q_acc + Q_dep + Q_inv): 축적 −C_ox(V − V_fb), 공핍 (C_ox γ²/2)(1 − √(1 + 4(V − V_fb)/γ²)), 반전 Q_dep(V_th) − C_ox(V − V_th) (고주파: −C_th(V − V_th), Q_inv = 0), V_fb = V_th − φ − γ√φ |
| PMOS Capacitor | `PMOSCapacitor` (p = −1) | 같은 식, 극성 전압 V = −(e_G − e_B) |

상태는 극성 게이트-기판 전압 V, 내부 변수는 게이트 전류 i, C(V) dV/dt = p i (C = dQ_G/dV).

## 식의 출처와 가정

MathWorks NMOS Capacitor 문서. 가정:
- PMOS는 NMOS 식의 극성을 뒤집은 것이고 V_th 기본값은 −1.1471 V다.
- 온도: φ(T)는 문서 식, V_fb는 측정 온도 값으로 두고 V_th(T) = V_fb + φ(T) + γ√φ(T)다.
- 처음 전압 기본값은 0이다. 표 (Lookup table) 선택지는 없다.

## 시험 모델 (`benchmarks/lib_electrical/mos_capacitors_fixtures.jl`)

3 sin(2π 1 kHz t) V → 100 Ω → 용량. M1 NMOS 기본값, M2 PMOS 고주파 320 K.

## 합격 기준

- DOPRI5와 BDF (rtol 1e-10)의 결과가 기준해와 상대 오차 1e-8 안에 든다.
