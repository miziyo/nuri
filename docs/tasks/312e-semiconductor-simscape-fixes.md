# 312e: 반도체 블록을 Simscape 기록에 맞추기

## 범위
정확도 점검 스레드가 PC Simscape 기록으로 찾은 반도체 식 차이 13가지 (docs/problems/171-pc-semiconductor-comparison.md)를
고친다. SRM (311z)처럼 Simscape 방식을 기본으로 하고, 예전 Nuri 방식은 키워드 선택지로 남긴다.
CSV, MATLAB 스크립트 (`benchmarks/matlab/simscape_lib_electrical_semiconductors.m`, `..._motors.m`)와 문서 170·171도 함께 넣는다.

## 고친 식과 선택지
| 번호 | 블록 | 기본 (Simscape) | 예전 방식 선택지 |
|---|---|---|---|
| 1 | NPN·PNP Bipolar Transistor | 데이터시트 점에서 I_S/β_F = I_b/expm1((V_be − I_b RB)/U), V_A = I_c/h_oe − V_ce + V_be,h, β_F = h_fe/(1 + (V_ce − V_be,h − U)/V_A). 새 매개변수 `collector_emitter_voltage_V` (PNP 기본 −5) | `datasheet_method=:simple` |
| 2 | BJT, JFET | 온도 모델을 켜면 접합 열전압도 시뮬레이션 온도로 계산 | 없음 (예전 식은 오류) |
| 3 | N/P-Channel JFET | 드레인 전류 p(channel − 2 I_GD) | `gate_drain_leakage=:physical` |
| 4 | N/P-Channel MOSFET | 채널 저항 = Rds_on − RS − RD, 과구동 = V_GS − I_D RS − V_th | `rds_on_includes_terminals=false` |
| 5 | NMOS·PMOS Capacitor | 고주파 반전 용량 = 문턱에서의 용량 (C_ox와 한 번 더 직렬 합성 안 함) | 없음 |
| 6 | SPICE Diode | IS, ISR, IKF, IBV, IBVL에 AREA·SCALE을 한 번만 곱함, GMIN에는 SCALE만 (PC 재측정 AREA 2, SCALE 3) | 없음 |
| 7 | SPICE Diode | 접합 용량이 두 단자 사이. Q = Q_dep(v 단자) + TT I_fwd(v 접합) | `capacitance_at_terminals=false` |
| 8 | SPICE NJFET·PJFET | BETA에 온도 보정 없음 | `beta_temperature_scaling=true` |
| 9 | SPICE NMOS·PMOS Level 3 | 채널 길이 변조의 gdsat에 속도 포화 뒤 전류 (SPICE3 mos3) | 없음 |
| 10 | SPICE 소자 전체 | 옛 SPICE 상수 q = 1.6021918e-19, k = 1.3806226e-23 (`ee_spice_thermal_voltage_V`) | 없음 |
| 11 | Light-Emitting Diode | 두 I-V 점은 단자 전압 (I R_S를 뺌), 광 출력 = k max(i, 0) | `iv_points_at_terminals=false` |
| 12 | Photodiode | 순방향 점도 단자 전압 | `iv_points_at_terminals=false` |
| 13 | Pressure Transducer | 음의 압력을 필터 앞에서 0으로 자름 | `clamp_before_filter=false` |

7번 식은 문서에 없어 E3 기록에 네 가설을 맞춰 골랐다: Q_dep(v) + TT I_fwd(v_d) 7.6e-9, Q_dep(v) + TT I_fwd(v) 5.1e-4,
둘 다 v_d이고 단자 사이 2.0e-4, TT I_d(v_d) 1.2e-3.

## 비교 방법 변경
- SPICE MOS Simscape 비교의 벌크 전류 행은 분모 하한 1e-10 A를 쓴다. 한계 1e-5는 그대로다. M1·P1·M2의 벌크 전류는 pA이고
  Simscape 기록은 mA 전류의 합에서 이 값을 얻으므로 1e-16 A 정도의 잡음이 있다 (171 문서). 드레인·게이트 행은 그대로 비교한다.
- Fully Differential Op-Amp의 미룬 5사례 (G1b, G1d, G2b, G2c, G4)를 비교 사례로 옮겼다 (공통 BDF 시작 걸음 고침, PR #248).
