# 038 준비 메모 — Simscape Driveline Dog Clutch

출처: MathWorks 문서 `sdl/ref/dogclutch.html` (R2026b, 2026-12-02 읽음). 소스는 암호화되어 있을 것이다 (확인할 것). 문서의 식은 일부뿐이다. 나머지는 검은 상자 시험으로 정한다.

## 블록 매개변수 (R2026a `get_param`, 기본값)

model = twomode, w_threshold 5 rpm, radius 50 mm, max_torque 1000 N·m, n_teeth 6, clutch_backlash 10°, clutch_stiffness 1e7 N·m/rad, clutch_damping 100 N·m·s/rad,
shift_linkage_twomode = logic, shift_linkage = PS, tooth_height 10 mm, ring_hub_gap 3 mm, back_stop true, transl_stiffness 1e6 N/m, transl_damping 1e3 N·s/m,
visc_fric_transl 100 N·s/m, engaged_fric_transl 100, disengaged_fric_transl 50, v_tol 0.1 m/s, f_tol 0.001 N, fric_coeff 0.05, direction positive,
engagement_velocity inf, engagement_overlap 3 mm, engagement_block_stiffness 1e7 N/m, engagement_block_damping 300 N·s/m, initial_state_engaged false,
init_pos 0, init_rel_angle 0, 열 포트 (thermal_port, temperature_TLU, max_torque_vector, interp/extrap, thermal_mass, T_init).

포트 (블록 기본 모양): LConn1, LConn2, RConn1, RConn2. 문서: H (허브), R (링) 회전 보존 포트, S (논리 또는 PS 입력, 또는 직선 보존 포트), X (출력: 결합 여부 또는 위치), T (열).

## 문서 요약 (`sdl/ref/dogclutch.html`)

모델 네 가지:
1. Two-mode (기본): 모드 차트, 치수 불필요. 변속 연결은 논리 신호 (기본) 또는 PS 신호. S 참이면 허브와 링의 상대 속도가 문턱 (w_threshold) 안일 때 결합, 거짓이면 풂. X 출력은 결합 여부. 문서에 모드 차트 규칙이 없다.
2. Friction clutch approximation: Fundamental Friction Clutch 위의 합성. 상태 풂·결합·잠김. 겹침이 최소 결합 위치를 넘으면 접촉력이 z에 비례해 늘고, 완전 결합에서 최대·잠김. max_torque를 넘으면 미끄러짐. 열 포트 지원.
3. Dynamic with backlash: 상태 풂·결합. 결합이면 백래시 있는 스프링·댐퍼:
   - T_C = −k_RH (φ − δ/2) − μ_R ω (φ > δ/2), 0 (|φ| < δ/2), −k_RH (φ + δ/2) − μ_R ω (φ < −δ/2).
   - 끝 멈춤: 이빨이 맞고 상대 각속도가 최대 결합 속도보다 작으면 결합 가능, 아니면 막힘.
   - 직선 마찰 F_Z = −k_K F_N tanh(4 v/v_th) − μ_T v, F_N = T_C / R_m.
4. Dynamic modal: S 직선 위치 z로 모드. 0 < z < gap 풂, gap + overlap에서 결합 (속도 차 < w_thr일 때만), gap 아래로 가면 풂 (이력). 속도 차가 크면 결합 막힘 스프링·댐퍼.

변속 연결 위치: z = 0 완전 풂, z = h + gap 완전 결합.

## 범위 판단 (제안)

- 검은 상자로 법칙을 정해야 할 양이 많다. 모델마다 따로 시험한다.
- 먼저 Two-mode (기본, 논리 입력)부터 시험한다: 결합 조건, 결합 순간의 처리 (충격량? 속도 맞춤?), 잠긴 상태의 토크 (무한 강성? 최대 토크?), 풂 조건.

## Two-mode 검은 상자 시험 (2026-12-02, `dog_probe1.m`~`dog_probe5.m`)

포트: LConn1 = S (입력), LConn2 = H, RConn1 = X (출력), RConn2 = R (모든 시험이 이 배치로 컴파일된다). 시험 모델: 관성 H, 관성 R (토크 τ_R), Dog Clutch H–R, ode15s 1e-10.

| 시험 | 조건 | 결과 |
|---|---|---|
| B | J 1 (1 rad/s), J 2 (0.8), S 1 (1 s) | 1 s에 잠김, 속도 (1·1 + 2·0.8)/3 = 0.86667 (운동량 보존) |
| E / F | 차이 0.4 / 0.6, S 1 | 0.4 < 5 rpm (0.5236)은 잠김 (0.2), 0.6은 안 잠김 |
| A | H 10 rad/s, R 0에서 2 rad/s², S 1 (0.5 s) | 차이가 0.5236이 되는 t = 4.7382에 잠김, 속도가 9.4764 → 9.7382로 뜀 (운동량) |
| D | 잠긴 뒤 τ_R 5000 | 최대 토크 없음 (잠김 유지) |
| C | 잠긴 뒤 S 0 (2 s) | 바로 풂 |
| G1~G4, L1, L3, L4 | S = 0.3, 0.5, 0.7, −1, 0.999, 1.001, 2 | 결합 안 함 (S가 정확히 1일 때만 결합) |
| Q1, R1, R2, R4, R6 | 잠긴 뒤 S = 2, 0.5, 0.999, −1, 1.5 | 풀리지 않음 (S가 정확히 0일 때만 풂) |
| Q3 | 처음 잠김, ω 1과 0.8 (J 1, 1), S 1 | 시작에서 0.9로 맞춤 |
| Q4 | 처음 잠김, S 0 | 시작에서 풂 |
| Q5 / Q6 | S 1 (0 s부터) / 풂 뒤 다시 1 | 시작에서 잠김 (0.2) / 다시 잠김 |

PS 방식 (`shift_linkage_twomode = PS`, S = 변속 위치 z [m]):
- 결합: z ≥ gap + engagement_overlap 이고 |ω_H − ω_R| < w_thr (P1 6 mm, P2 gap 2 → 5 mm, P4 overlap 1 → 4 mm, P3·P5 tooth height 바꿔도 6 mm).
- 풂: z < gap (P1 2.98 mm에서, P2 1.98 mm에서). 이력이 있다.
- 위치가 먼저 넘고 속도가 나중에 맞으면 속도가 문턱에 닿을 때 결합한다 (Q2: t = 0.953).
- X 출력: 결합 전 min(max(z, 0), gap + overlap), 결합 뒤 min(z, gap + h) (Q2: 6 mm에 멈춤, H3: 20 mm 입력 → 13 mm).
- 논리 방식의 X 출력: 결합 1, 풂 0.

정리 (Two-mode):
- 모드 0 (풂), 1 (잠김). 잠김은 강체 (Δω = 0), 토크 제한 없음.
- 결합 조건 E: 논리 S == 1 (PS: z ≥ gap + overlap) 이고 |Δω| < w_thr. 결합할 때 운동량 보존 충격으로 Δω = 0.
- 풂 조건: 논리 S == 0 (PS: z < gap).
- 결합 경로 셋: (1) 속도 차가 문턱으로 들어옴 (감시 함수 사건), (2) 입력이 바뀌는 순간 (계단), (3) 시작.

## Nuri 구현 문제

현재 충격량 되맞춤 (`velocity_reset` → `impulse_reset!`)은 `apply_event!` (부품 감시 함수 사건)에서만 불린다. 시작 (`start_mode!`)과 다른 블록의 사건 뒤 모드 정리 (`refresh_mode!` → `settle_network_modes!`)는 `next_mode`만 부른다. 그래서 입력 계단이나 시작에서 결합하면 속도 차가 남는다. 해결 후보:
1. 모드 정리에서도 되맞춤을 부른다 (부품이 고르는 새 인터페이스, 기본 끔 → 기존 결과 불변).
2. 입력 계단 시각에 부품 감시 함수가 같은 사건으로 잡히게 한다 (사건 동시 처리 순서에 기댐, 불안정).

## 6차 시험 (`dog_probe6.m`): 결합 충격과 시작 규칙

| 시험 | 연결 | 결과 |
|---|---|---|
| T1 | 관성 H — 스프링 100 — 클러치 H (질량 없는 마디) | 잠기는 순간 클러치 H 마디가 R 관성 속도 (0)로 뛴다 (스프링은 충격을 전하지 않음) |
| T2 | 각속도 원천 (0.4) — H | R이 0.4로 뛴다 (무한 관성) |
| T3 | R 쪽 Simple Gear 비 2 | 반사 관성 J/4로 운동량 보존: 0.4 / 1.25 = 0.32 (JR −0.16) |
| T4 | 기어, 차이 1.0 | 결합 안 함 |
| U1 | 처음 잠김, 차이 1 > 문턱, S 1 | 시작에서 풂 |
| U2 | 처음 잠김, S 0.5 | 시작에서 풂 (유지 규칙은 시작에 적용되지 않음) |

시작 규칙: initial_state_engaged와 관계없이 시작 상태 = 결합 조건 (S == 1 이고 |Δω| < w_thr)이고, 참이면 운동량 보존으로 맞춘다 (Q3, Q5, U1, U2). 충격 규칙은 Nuri `impulse_reset!` (032)의 계산과 같다 (강체로 이어진 관성으로 운동량 보존).

Synchronizer가 쓰는 Dog Clutch 모델: `sdl.enum.synchronizer_dog_clutch_model` = clutch, backlash, dynamicmodal (Two-mode는 쓰지 않는다).

## 시제품 (`dog_prototype.jl`, 2026-12-02)

- `DogClutchP` (Two-mode, 논리·PS)와 모드 정리 패치 (부품이 고르면 시작과 사건 뒤 모드 정리에서 되맞춤을 부름, `derivatives!`/`outputs!` 감싸개는 되맞춤 없음).
- 처음 감시 함수 w − |Δω|는 시험 A에서 결합을 놓쳤다: DOPRI5가 한 걸음에 Δω를 +10에서 −6으로 넘겨 걸음 양 끝이 모두 음수였다. 단조로운 두 함수 g1 = w − Δω, g2 = w + Δω로 나누고, 결합 여부는 사건에서 확인한다.
- Simscape 대비 (DOPRI5 1e-10, 기록 4001개): A 8.1e-13, B 6.7e-16, E·F·Q3·Q5 0, Q6 1.2e-14, Q2 2.2e-13. P1, T3, Q2는 사건 시각과 같은 기록 한 점에서만 다르다 (Simscape는 사건 뒤, Nuri는 사건 앞 값을 기록). 벤치마크는 기록 시각이 사건 시각과 겹치지 않게 고른다.
- T2 (속도 원천에 직접 결합)는 Nuri의 기존 한계 "dependent states driven by inputs"로 풀리지 않는다 (Dog Clutch와 무관).
