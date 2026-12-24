# 312v 보고서: N-Channel IGBT (식 방식)

## 구현한 것
- `packages/NuriNetwork/src/lib_electrical/igbt.jl`:
  - `EEIGBTCore`: MOSFET (드레인 = PNP 베이스) + PNP. 식은 PC 측정 `docs/problems/312s-pc-probe.md` 1절.
    I_cc = I_S (e^(V_EB/φ) − 1), I_ec = I_S (e^(−V_BC/φ) − 1), 베이스 KCL I_cc/BF + I_ec = I_D,
    i_C = (I_cc − I_ec)(1 + V_BC/VAF) + I_cc/BF, MOSFET 2차식 + GMIN 1e-12 S. TF > 0이면 베이스 전하 q = TF I_cc
    (상태 V_EB + 전하 전류).
  - `NChannelIGBT` (합성 부품, 포트 G, C, E): R_G, R_C, R_E, 안쪽 부품, 용량 C_GE, C_GC, C_CE.
  - 상수 맞춤: I_S는 (게이트 0 V, V_ces, I_ces), K는 (V_ge,sat, I_ce,sat, V_ce,sat; R_C·R_E 강하와 V_GS = V_GE − R_E i 포함).
  - 온도: `:none`, `:ices_vcesat` (T₂에서 I_ces2·V_ce,sat2를 지남, ln I_S는 1/T에 직선, V_th는 T에 직선),
    `:vcesat_eg` (I_S Arrhenius, V_th는 T₂에서 V_ce,sat2를 지나게). K(T) = K (T/T_m)^BEX.
  - 용량 `:input` (C_ies, C_res, C_oes), `:terminal` (C_GE, C_GC, C_CE), 모두 고정값.
- 케이스 키 `n_channel_igbt` (`case_registry_312v.jl`).
- 벤치마크 `benchmarks/lib_electrical/bench_igbt.jl` (fixture `igbt_fixtures.jl`, 11사례). 단위 시험
  `packages/NuriNetwork/test/lib_electrical/igbt.jl`.

## 테스트 결과 (Simscape 기록, 열 최대 크기로 나눈 최대 차이, BDF rtol 1e-8, 원천이 꺾이는 시각 뺌)
| 사례 | i_C | 다른 열 |
|---|---|---|
| 출력 특성 V_GE 7, 10, 15 V | 8.1e-5, 6.6e-5, 4.2e-5 | i_G 1.2e-6 |
| 전달 특성, 누설 (700 V) | 5.9e-5, 1.1e-8 | i_G 6.5e-5 |
| 고온 `:ices_vcesat` (398.15 K) | 2.3e-4 | |
| 고온 `:vcesat_eg` | 0.16 (다름, 아래) | |
| 게이트 전하 (1 A) | 1.9e-6 | v_CE 8.3e-6 |
| 저항 부하 스위칭 | 5.7e-6 | i_G 1.2e-5 |
| 유도 부하 스위칭 (환류 다이오드) | 2.1e-4 (꺼지는 순간 한 점) | v_CE 3.7e-6 |
| 꼬리 전류 TF 1 µs | 5.2e-5 | i_G 1e-4 |

## 명세와 다른 점
- **K 맞춤이 Simscape와 9e-5 다르다.** Nuri 1.972817, Simscape 1.972641 (기록의 MOSFET 전류에서 역산). 같은 K를 넣으면
  Nuri 정적 풀이는 V_CE(400 A) = 2.600155 V다 (목표 2.6 V). Early 항, 열전압 상수, 강하 위치 가설 9개를 시험했지만 맞는 조건을
  찾지 못했다. 정적 전류 차이 6.6e-5, T₂ V_th 차이 0.8 mV (5.22458 대 5.22379 V)가 여기서 나온다.
- **`:vcesat_eg` 방식의 V_th(T)를 찾지 못했다.** Simscape는 398.15 K에서 5.57237 V (기록에서 역산 확인)다. "T₂에서
  V_ce,sat2 = 3 V를 지나는 V_th"는 6.04 V가 되어 맞지 않는다. I_S, K, 열전압 조합 7개를 시험했다. 이 방식은 비교만 하고
  판정하지 않는다. N-Channel IGBT를 `comparison_coverage.jl` STILL_DIFFERENT에 넣었다.
- 용량은 리드 저항 바깥 단자 (G'–E, G'–C)에 붙는다. 게이트가 떠 있는 게이트 전하 사례에서 V_GE/V_CE가 단자 전압으로
  C_GC/(C_GE + C_GC)와 같아서 정했다 (안쪽 마디에 두면 V_CE 0.8 % 차이).
- 아직 없는 것: 표 방식 (2차원·3차원 i_C 표, TT), 표 용량, 비선형 C_GC (산화막), 열 포트 → 다음 묶음 (같은 PR의 312w 보고서).

## 겪은 문제
| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 게이트가 문턱을 넘는 순간 야코비안 무한 | Newton이 접합 순방향 전압을 크게 올려 지수가 넘침 | `newton_step_scale`로 접합 전압 상승을 0.2 V로 제한 | 해결 |
| 게이트 전하 사례 LU 특이 | BDF 예측값에서 V_BC 순방향 → 지수 접선 (x = 80) 기울기 10³¹ | 지수 접선을 x = 40 (약 1 V)에서 시작 (물리 범위 값은 같음) | 해결 |
| 정적 사례 Newton 안 모임 | 용량 직렬 저항 1e-6이 이상 전압원 사이에 놓여 반올림 잡음 | 용량 직렬 저항 0 | 해결 |
| K 맞춤 9e-5 차이, `:vcesat_eg` V_th | Simscape 맞춤 조건 모름 | 보고서에 적고 STILL_DIFFERENT | 받아들임 |

## 질문
없음
