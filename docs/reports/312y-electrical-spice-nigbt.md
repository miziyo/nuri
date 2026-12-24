# 312y 보고서: SPICE NIGBT (Hefner)

## 구현한 것
- `packages/NuriNetwork/src/lib_electrical/spice_nigbt.jl`:
  - `EENIGBTCore` (포트 G, C, E, 안쪽 베이스 B): Hefner IGBT 모델. 식은 PC 측정 `docs/problems/312s-pc-probe.md` 4절
    (Simscape 블록을 밖에서 측정해 공개 Hefner 식과 맞춘 것).
  - 상태 (v_GE, v_BE, y), 내부 변수 (C_ref v̇_GE, C_ref v̇_BE, C_y ẏ) [A]. y는 이미터 접합 전압이고
    P₀ = (n_i²/N_B)(e^(y/φ_T) − 1), Q = P₀ q A L tanh(W/2L)이다. 그러면 V_ebd = y + (φ_T − D/μ_n) ln(1 + P₀/N_B)이고
    I_T = (V_CB − V_ebd)/R_b (R_b = W/(q A μ_eff n_eff))로 바로 나온다. 셋째 내부 식은 dQ/dt = ∂Q/∂y ẏ + ∂Q/∂v_bc v̇_bc =
    I_T − I_css − I_bss − I_ccer이다.
  - MOSFET (B → E), 증배 전류 (B → E), 전하 (C_gs, 비선형 게이트-드레인, 드레인-소스 공핍).
  - `SpiceNIGBT(; AGD, AREA, MUN, MUP, NB, KF, KP, VT, THETA, TAU, WB, JSNE, BVF, BVN, CGS, COXD, VTD, initial_charge_C)`
    (Simscape 매개변수 이름과 단위, 기본값은 PC 측정 6절).
- 케이스 키: `spice_nigbt` (`case_registry_312y.jl`).
- 벤치마크 `benchmarks/lib_electrical/bench_spice_nigbt.jl` (Simscape 8사례), 시험 회로 `nigbt_fixtures.jl`.
- 단위 시험 `packages/NuriNetwork/test/lib_electrical/spice_nigbt.jl` (기록 안쪽 값, 게이트-드레인 전하, 자동 미분, Simscape 2사례, 매개변수, 케이스 키).

## 테스트 결과 (Simscape 기록, 열 최대 크기로 나눈 최대 차이, BDF rtol 1e-8, 한계 2e-4)
| 사례 | v_GE | v_CE | i_C |
|---|---|---|---|
| sn_out_6 (V_GE 6 V, 0 → 60 V) | 5.3e-10 | 2.2e-6 | 8.3e-5 |
| sn_out_8 | 1.5e-10 | 2.4e-6 | 2.1e-5 |
| sn_out_10 | 1.2e-10 | 2.7e-6 | 1.1e-5 |
| sn_out_15 | 9.3e-11 | 4.6e-6 | 4.0e-6 |
| sn_high (V_GE 8 V, 0 → 600 V, 증배) | 8.3e-10 | 1.4e-6 | 4.4e-5 |
| sn_switch_r (300 V, 30 Ω) | 1.0e-5 | 8.6e-6 | 8.5e-6 |
| sn_switch_tau (TAU 2 µs) | 1.5e-4 | 2.2e-5 | 2.2e-5 |
| sn_switch_l (300 µH + 30 Ω, 환류 다이오드) | 3.0e-5 | 4.4e-5 | 3.7e-5 |

- 단위 시험 41개 통과. 벤치마크 24개 통과.
- 상수 k: SPICE2 값 1.3806226e-23이 V_ebd 기록과 1e-6 V 안에서 맞는다 (1.3806503e-23이면 1.4e-5 V 차이).

## 명세와 다른 점
- **증배 전류가 들어가는 곳**: PC 측정은 M 식만 적었다. sn_high 기록에서 I_bss − I_mos = (M − 1)(I_mos + I_css)
  (BV 1004 V, 세 점에서 같음)을 찾았다. 안쪽 베이스 B에서 이미터로 흐른다 (I_ccer도 곱에 넣었다, 정적 사례에서는 0).
- **상태를 Q 대신 접합 전압 y로** 두었다. Q를 상태로 두면 Q ≈ 0에서 V_ebd의 로그가 특이해 BDF 걸음이 실패했다.
- 이미터 접합 최소 용량 1 pF를 Nuri가 더했다 (∂Q/∂y + 1e-12 F). Q ≈ 0에서 ∂Q/∂y가 1e-18 F까지 작아져 회로망 Newton이
  수렴하지 않았다. 정상 Q (1e-6 C 이상)에 비해 무시할 크기다.
- y/φ_T > 40 (y ≈ 1 V)은 지수의 접선이다 (BDF 예측값이 넘쳐도 유한하게).
- V_bc + 0.6 < 0.06 V 아래 공핍 폭과 드레인-소스 전하는 직선 연장이다.
- **시작값**: Simscape는 시작 때 Q를 따로 맞춘다 (sn_switch_r t = 0에 게이트가 꺼져 있어도 Q 1.67e-5 C, 10 A 전도).
  Nuri는 용량 전압 0, Q = `initial_charge_C` (기본 0)에서 시작한다. 스위칭 사례는 기록 t = 0의 Q를 넣어 비교했다.
- 전자-정공 산란 이동도 감소 (PC 측정 0.03 %), 생성 전류, 온도 의존은 없다 (소자 온도 300.15 K 고정).

## 겪은 문제
| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 정적 사례 BDF 걸음이 너무 작음 (t = 2e-11) | 상태 Q ≈ 0에서 V_ebd = φ_T ln(1 + P₀ N_B/n_i²)가 특이 | 상태를 접합 전압 y로 | 해결 |
| 회로망 Newton 수렴 실패 (t = 5e-11) | ∂Q/∂y가 1e-18 F로 셋째 식의 계수가 너무 작음 | 최소 용량 1 pF | 해결 |
| sn_switch_r 회로망 특이 | 시작 직후 ẏ가 1e13 V/s라 BDF 예측값의 y가 넘쳐 e^(y/φ_T)가 무한대 | y/φ_T > 40은 접선 | 해결 |
| sn_switch_r 처음 6 µs가 다름 (V_CE 296 V 대 86 V) | Simscape는 시작 Q를 전도 상태로 맞춘다 | `initial_charge_C`에 기록 t = 0의 Q | 해결 |
| 자동 미분과 차분이 다름 (V_bc ≈ 1 V) | 1/(1 − r⁴) − 1의 소거 오차 (차분이 틀림) | r⁴/(1 − r⁴)로 계산 | 해결 |

## 질문
- 없음.
