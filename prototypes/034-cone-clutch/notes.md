# 034 준비 메모 — Simscape Driveline Cone Clutch

출처: R2026a `sdl/+sdl/+clutches/cone_clutch.ssc` (공개 소스, 316줄). 2026-12-01 검수 에이전트가 읽음.

## 구조

- 안쪽 부품은 `sdl.brakes.rotational.rotational_friction` 하나다. 032의 `LoadedContactRotationalFriction`과 같은 블록이다.
- 넘기는 값:
  - 기하는 `:radius`이고 r_eff = (d_o³ − d_i³) / ((d_o² − d_i²) · 3 sin θ). θ는 원뿔 반각이다.
  - μ_s, μ_k, w_tol, force_min, initial_state_locked는 그대로 넘긴다.
  - **mu_visc는 0으로 고정해서 넘긴다.** 블록의 `mu_visc` 매개변수는 화면에 있지만 쓰이지 않는다. Simscape로 확인해야 한다.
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
