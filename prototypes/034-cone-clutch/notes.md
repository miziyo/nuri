# 034 준비 메모 — Simscape Driveline Cone Clutch

출처: R2026a `sdl/+sdl/+clutches/cone_clutch.ssc` (공개 소스, 316줄). 2026-12-01 검수 에이전트가 읽음.

## 구조

- 안쪽 부품은 `sdl.brakes.rotational.rotational_friction` 하나다. 032의 `LoadedContactRotationalFriction`과 같은 블록이다.
- 넘기는 값:
  - 기하는 `:radius`이고 r_eff = (d_o³ − d_i³) / ((d_o² − d_i²) · 3 sin θ). θ는 원뿔 반각이다.
  - μ_s, μ_k, w_tol, force_min, initial_state_locked는 그대로 넘긴다.
  - **mu_visc는 0으로 고정해서 넘긴다** (소스 119행 `mu_visc = {0,'N*m/(rad/s)'}`). 블록의 `mu_visc`는 화면 (UIGroup Friction)에만 있고 식에는 쓰이지 않는다 (2026-12-01 소스 확인: 76, 119, 304행뿐). K1의 Simscape 모델에 mu_visc = 0.05를 넣어 결과로도 확인한다.
- 검사: d_i > 0, d_o > d_i, 0 < θ ≤ 90°.

## 변속 연결 두 가지 (`shift_linkage`)

1. PS (기본값): 입력 N [N]을 수직력으로 쓴다. X = 0이다.
2. conserving: 직선 포트 S와 위치 상태 x를 가진다. der(x) = v_S.
   - 뒤 멈춤: back_stop이고 x·dir < 0이면 F_back = k x + c v_S, 아니면 0이다.
   - 링 멈춤: x·dir ≥ gap이면 F_stroke = k (x − gap·dir) + c v_S, 아니면 0이다.
   - S의 힘: f_S = F_back + F_stroke + b_l v_S.
   - 수직력: N = F_stroke · dir. 감쇠 때문에 음수일 수 있고, 그때는 force_min 아래라 마찰이 0이다.
   - 기본값: gap 3 mm, k 1e6 N/m, c 1e3 N·s/m, b_l 100 N·s/m, dir +1, init_pos 0, back_stop true.
   - 초기값 검사: 풀림이면 init_pos·dir ≤ gap, 잠김이면 init_pos·dir ≥ gap.

## 034 범위 안

- Cone Clutch, 두 변속 연결 모두 구현한다.
- conserving 연결은 x에 꺾임이 둘 있다 (x·dir = 0, gap). 030 Hard Stop처럼 모드별 매끄러운 법칙과 감시 함수로 다룬다 (memory mode-wise smooth laws).
  - 클러치 모드 (032, 5개)와 연결 모드 (뒤 접촉, 빈 구간, 링 접촉 3개)의 곱이 된다.

## 다음 단계

1. mu_visc가 무시되는지 Simscape로 확인한다.
2. 시험 모델 K1~K4를 정한다 (PS 2개, conserving 2개, 잠김·풀림 사건 포함).
3. 시제품, BigFloat 기준해, Simscape 모델, 시험 속도 판정을 만든다.
4. 명세를 쓰고 kiro를 실행한다.

## 묶음 3에 남은 블록

- Synchronizer와 Double-Sided Synchronizer: Dog Clutch, Cone Clutch, Translational Detent를 조립한 것이다.
- Dog Clutch, Rotational Detent, Translational Detent, Disc Brake: 암호화되어 있다 (.sscp). 032처럼 검은 상자 시험이 필요하다.

## 설계 (2026-12-01 검수 에이전트)

- 연결 힘은 030 `TranslationalHardStop(model=:full_damped)`와 같은 법칙이다. 경계는 dir +1이면 아래 0 (뒤 멈춤), 위 gap (링). dir −1이면 위 0 (뒤 멈춤), 아래 −gap (링). back_stop이 false면 뒤 경계가 없다.
  - 접촉 힘이 경계에서 c·v만큼 뛴다 (감쇠). 그래서 감시 함수가 꼭 필요하다.
- 포트: PS는 (B, F)와 입력 N. conserving은 (B, F, S). S는 한 포트 (땅 기준)이고 x' = v_S다. 출력 X = x는 conserving만 가진다.
- 타입: `ConeClutch{:ps}`와 `ConeClutch{:conserving}` (매개변수 타입, 다중 디스패치). 생성자 `ConeClutch(; shift_linkage=:ps, ...)`.
- 모드: 회로망 모드는 정수 하나다. conserving은 클러치 모드 c ∈ {−1, 0, 1, 2, 3}과 연결 모드 l ∈ {−1 아래 접촉, 0 빈 구간, 1 위 접촉}을 한 정수로 묶는다: mode = 10 (l + 1) + (c + 1). 도우미 함수로 나누고 합친다.
- 감시 함수 5개: 클러치 3개 (032 그대로) + 연결 2개 (030 :full_damped의 경계 감시: 빈 구간에서 x − 위, 아래 − x; 접촉에서 경계 − x 또는 x − 경계).
- 되맞춤: `impulse_reset!`이 `reset_free_mode(component)`, `reset_probe_mode(component)` 상수로 모드를 바꾼다. 이러면 연결 모드가 없어진다. 인터페이스에 `reset_free_mode(component, mode)`, `reset_probe_mode(component, mode)` (기본값은 1인자 함수를 부른다)를 더하고 `impulse_reset!`이 2인자를 부르게 한다. ConeClutch{:conserving}은 연결 모드를 지킨다.
- N의 force_min 꺾임에는 감시 함수를 두지 않는다 (032 PS 입력과 같다).

## 검토 뒤 고친 설계와 시제품 결과 (2026-12-02)

- N은 conserving에서 입력이 아니다 (S 절점 속도에 달린다). 그래서 링 접촉을 N < N_min (l = 1)과 N ≥ N_min (l = 2)로 나누고 감시 함수 N − N_min을 둔다. 모드마다 식이 일차라 `is_linear = true`가 성립한다. 미끄럼 모드의 토크 식은 S 열에 ∂tK/∂v_S = ±μ_k r c dir를 더한다.
- 링에 닿는 순간 새 연결 모드는 그 점의 N = c v_s에 달린다. 그래서 `next_mode(component, mode, guard, view, point)` (기본값은 3인자 함수)를 더했다. `apply_event!`와 모드 정착이 5인자를 부른다.
- 감시 함수 순서: 연결 2개가 먼저, 클러치 3개가 뒤 (`guard_directions = (1, 1, 1, 1, 0)`). 모드 정착은 앞 감시 함수부터 바꾸므로, 처음 잠김 (K4)이 한계 0인 임시 연결 모드에서 풀리는 오류를 막는다 (시제품에서 실제로 생겼다).
- 경계: 뒤 접촉은 s < 0 (엄격), 링 접촉은 s ≥ gap (포함). 030 Hard Stop의 초기 모드 (`x <= 경계`)와 다르다.
- 인터페이스 변경은 `interface.patch`. 변경 뒤 벤치마크 1740개 통과, 값은 033 기록과 같다 (시간만 다름).
- 시제품 (`cone_prototype.jl`) 결과: K1 사건 3, K2 5, K3 11, K4 6. 세 방법 모두 같은 사건 수.
- Simscape (`benchmarks/matlab/simscape_cone.m`, ode15s 1e-10) 대비 시제품 DOPRI5 1e-12의 상대 차이: K1 1.1e-9, K2 6.0e-9, K3 9.3e-10, K4 6.0e-9.
- K1 Simscape 모델은 mu_visc = 0.05인데 차이가 1e-9 수준이다. 블록이 mu_visc를 쓰지 않음을 결과로도 확인했다.
- 기준해 (`reference.jl`)의 사건 시각은 시제품과 소수 6자리까지 같다.
