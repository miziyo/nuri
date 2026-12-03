# 048 — Modal Dog Clutch 링이 앞 멈춤에서 시작하는 경우

먼저 `AGENTS.md`, `ROADMAP.md`의 "2단계 작업" 표, `docs/problems/046-synchronizer.md` (문제 0.4), `docs/tasks/040-modal-dog-clutch.md` ("모드와 감시 함수" 절)를 읽는다. 참고:

- `prototypes/048-modal-front-start/notes.md`: 조사 경위와 Simscape 시험 결과.
- `prototypes/048-modal-front-start/experiment_front_start.patch`: 검수 에이전트의 시험 고침 (`velocity_reset` 규칙 1에 다섯 줄).
- `prototypes/048-modal-front-start/front_probe.m`, `edge_probe.m`, `front_reference.m`: Simscape 시험 스크립트. `front_reference.m`이 벤치마크 기준 CSV를 만든다.
- `prototypes/048-modal-front-start/front_nuri.jl`, `measure_front.jl`, `measure_si2.jl`, `edge_nuri.jl`: Nuri 측정 스크립트.

시제품은 코드 규칙을 따르지 않는다. 동작은 이 명세의 글을 따른다.

## 목표

Dynamic modal Dog Clutch (`ModalDogClutch`)의 링이 앞 멈춤 위치 (dir · X(0) = gap + h)에서 시작하면 Simscape처럼 링을 앞 멈춤 접촉에서 시작한다.
그다음은 040의 접촉 규칙을 그대로 따른다: 반력이 f_tol을 넘어 링을 당기면 링 속도를 −dir · v_tol로 되맞추고 뗀다. 아니면 접촉에 머문다.

## 배경

### 결함 (046 문제 0.4)

- 046 처음 상태 시험 SI2 (Synchronizer, dynamicmodal, locked, dog X0 = 15 mm = gap 5 + h 10)가 Simscape와 상대 0.16 다르다.
- 원인: 040의 앞 멈춤 접촉 규칙 5는 "rate > 0"일 때만 접촉에 들어간다. 시작에서 링 속도는 0이라 Nuri는 링을 자유로 둔다. Simscape는 링을 접촉에서 시작하고, 당기는 힘이 f_tol을 넘자마자 v_tol로 뗀다.

### Simscape 시험 (단독 Dog Clutch, 040 검은 상자 시험 모델, J_H 0.01, J_R 0.02, 질량 0.5 kg, 기본 매개변수)

| 시험 | X0 | 힘 | 그 밖 | Simscape 처음 링 속도 | 결과 |
|---|---|---|---|---|---|
| F0 | 13 mm | 0 | | 0 | 앞 멈춤에 머묾 |
| FN | 13 mm | −50 N | | −0.1 m/s (= −v_tol) | 뗌, 0.05 s에 뒤 멈춤 |
| FN5 | 13 mm | −5 N | | −0.1 m/s | 뗌 (작은 힘도 f_tol 0.001 N을 넘음) |
| FP | 13 mm | +50 N | | 0 | 앞 멈춤에 머묾 |
| FT | 13 mm | −50 N | f_tol 100 N | 0 | 반력 50 < 100이라 머묾 |
| VT0 | 13 mm | −50 N | v_tol 0 | 0 | 0으로 뗌 |
| NEG | −13 mm | +50 N | direction negative | +0.1 m/s | 거울 |
| G5 | 15 mm | −50 N | gap 5 mm | −0.1 m/s | 같음 |
| FIN | 12.999 mm | −50 N | | 0 | 자유 (접촉 아님) |
| E14 | 12.99999999999999 mm | −50 N | | 0 | 자유 |
| EM | 0.013 m (단위 m로 입력) | −50 N | | 0 | 자유 |

- Simscape는 실수 비교 dir · X0 ≥ gap + h를 그대로 쓰는 것으로 보인다. 13 mm는 단위 바꿈 뒤 13 · 0.001 = 0.013000000000000001이고 gap + h = 0.003 + 0.01 = 0.013000000000000001이라 같다. 0.013 m로 입력하면 0.013 < 0.013000000000000001이라 자유다 (EM).
- 같은 위치를 단위만 바꿔 입력했는데 결과가 0.17 mm 다른 것은 반올림의 우연이다. Nuri는 2 ulp 허용 범위를 둔다 (아래 "결정 이유").

### 시험 고침의 효과 (`measure_front.jl`, `measure_si2.jl`, DOPRI5와 BDF rtol 1e-10, atol 1e-13)

| 시험 | 고친 뒤 X 차이 최대 [m] (DOPRI5, BDF) | 지금 (main) |
|---|---|---|
| FA (13 mm, −50 N) | 6.7e-13, 2.1e-12 | 6.8e-4 |
| FB (13 mm, −5 N) | 1.2e-12, 9.9e-13 | 5.0e-4 |
| FC (13 mm, +50 N) | 0, 0 (사건 0) | 1.7e-18 (사건 1, 뺀 기록 1) |
| FD (f_tol 100) | 0, 0 | 2.8e-3 |
| FE (direction negative) | 1.1e-13, 1.5e-12 | 4.3e-4 |
| FF (gap 5 mm, 15 mm) | 1.1e-13, 1.5e-12 | 4.3e-4 |
| FG (v_tol 0) | 3.4e-14, 1.5e-12 | 같음 |
| FH (12.999 mm, 대조) | 1.8e-12, 3.4e-12 | 같음 |
| SI2 Synchronizer 상대 차이 | 5.7e-10, 4.9e-9 | 0.164 |

## 구현할 것

### `velocity_reset` 규칙 1 (`packages/NuriNetwork/src/modal_dog_clutch.jl`)

규칙 1 (풀린 자유 링, 감시 1, |Δω| ≤ w: 잠김 충격)의 반환 모드만 바꾼다:

- 아래 두 조건이 모두 맞으면 새 모드는 (rot 1 잠김, ring 3 앞 접촉)이다. 나머지 값 (목표 속도 0, 맞춤 위치 `nothing`, 경로 1)은 지금과 같다.
  1. 결합 좌표 u = dir · X ≥ (gap + h) − 2 · `eps(gap + h)`. 여기서 gap + h는 `ring_hub_gap_m + tooth_height_m`으로 한 번 계산한다.
  2. 링 속도 rate = dir · v_S = 0 (`==`).
- 아니면 지금처럼 (1, 1)이다.

이 조건은 시작에서만 맞는다. 실행 중의 결합은 u = gap + ov < gap + h에서 일어난다.
rate ≠ 0이면 지금과 같다: rate > 0이면 규칙 5가 곧 충돌로 접촉시키고, rate < 0이면 링은 멈춤에서 멀어진다.

그다음은 기존 규칙이 처리한다 (새 코드 없음):

- 시작 모드 정리가 ring 3의 감시 3 (−dir · q − f_tol)을 본다. 양수이면 규칙 7이 링 속도를 −dir · v_tol, 위치를 dir · (gap + h)로 되맞춘다.
- 감시 3이 음수이면 링은 접촉에 머문다.

설명 추가:

- `velocity_reset` docstring의 규칙 목록에서 규칙 1에 위 조건을 적는다. 왜 시작에서만 맞는지, 왜 2 ulp인지 (Simscape는 실수 그대로 비교한다. 단위 입력에 따라 같은 위치가 다르게 판정되지 않게 한다) 한두 줄로 적는다.
- 구조체 docstring (또는 처음 모드 설명 주석)에 "dir · X(0) = gap + h이고 속도 차가 w 안이면 링은 잠김과 앞 접촉에서 시작한다"를 적는다.
- 코드 주석에 규칙의 근거 (Simscape 시험 FN, FP, FT)를 짧게 쓴다.

### 벤치마크 고정 모델 (`benchmarks/modal_dog_clutch_fixtures.jl`)

검은 상자 시험 8개를 더한다. `MODAL_PROBE_NAMES`, `MODAL_PROBE_END_S`, `build_modal_probe_system`에 넣는다. 기록은 기존과 같이 `MODAL_PROBE_STEPS` (1000)이다. 모두 J_H 0.01, ω_H0 0, J_R 0.02, ω_R0 0, τ_H 0, 질량 0.5 kg, F2 0이다.

| 이름 | 클러치 (그 밖은 기본값) | F1 [N] | 끝 시각 [s] |
|---|---|---|---|
| FA | `initial_position_m=0.013` | −50 | 0.05 |
| FB | `initial_position_m=0.013` | −5 | 0.05 |
| FC | `initial_position_m=0.013` | 50 | 0.05 |
| FD | `initial_position_m=0.013, force_tolerance_N=100` | −50 | 0.01 |
| FE | `direction=:negative, initial_position_m=-0.013` | 50 | 0.01 |
| FF | `initial_position_m=0.015, ring_hub_gap_m=0.005` | −50 | 0.01 |
| FG | `initial_position_m=0.013, velocity_tolerance_m_s=0` | −50 | 0.01 |
| FH | `initial_position_m=0.012999` | −50 | 0.05 |

- 기준 CSV `benchmarks/data/modal_probe_F<A~H>.csv`는 검수 에이전트가 이 명세 커밋에 넣었다 (`front_reference.m`, Simscape ode15s RelTol 1e-10, AbsTol 1e-12, 기록 1001개, 기존 `modal_probe_*.csv`와 같은 형식).
- docstring의 시험 목록과 출처 주석에 새 8개와 `front_reference.m`을 적는다.

### Synchronizer 처음 상태 시험 SI2 (`benchmarks/synchronizer_fixtures.jl`)

- `SYNCHRONIZER_INITIAL_STATE_MODELS`와 `SYNCHRONIZER_MODEL_CONFIGS`에 SI2를 더한다: `single_model(; dog_model=:dynamicmodal, load=SYNCHRONIZER_INITIAL_LOAD, initial_state=:locked, dog_x=0.015, cone_x=0.0032, speeds=(10.0, 10.0))`. SI1과 같고 dog 모델만 dynamicmodal이다.
- 기준 CSV `benchmarks/data/synchronizer_init_SI2.csv`는 이 명세 커밋에 있다 (`prototypes/046-synchronizer/init_probe.m`의 SI2, 다른 SI CSV와 같은 형식).
- `synchronizer_outputs`와 docstring, 출처 주석에 SI2를 더한다. SI2를 뺀 이유를 적은 주석 (있으면)을 지운다.

## 기존 테스트 변경

사용자 결정 (2026-12-04): 아래 기준값을 새 값으로 바꾼다. 시험 고침으로 전체 테스트와 벤치마크를 돌리면 이것만 바뀐다 (값은 모두 한계 안, MD2 오차는 같거나 조금 작다).

| 파일 | 지금 | 바꿀 것 | 이유 |
|---|---|---|---|
| `packages/NuriNetwork/test/modal_dog_clutch.jl` 248행 | MD2 사건 수 7 | 6 | MD2는 X0 = −13 mm (direction negative, 앞 멈춤)에서 시작한다. 지금은 링을 자유로 두어 t = 1.7e-10 s에 앞 멈춤 충돌 사건이 하나 생긴다. 고친 뒤에는 접촉에서 시작해 그 사건이 없다. 나머지 6개 사건 시각은 같다 (1e-15 s 안) |
| `benchmarks/bench_modal_dog_clutch.jl` 19행 | MD2 사건 수 7 | 6 | 같은 이유 (DOPRI5, BDF, NDF 모두 6) |

추가 (구현 에이전트 질문, 2026-12-04): `modal_dog_clutch.jl`의 testset "5. 사건과 막힘"은 `MODAL_PROBE_NAMES` 전체를 돌며 `expected_events`에서 사건 수를 찾는다.
FA~FH를 `MODAL_PROBE_NAMES`에 더하므로 `expected_events`에 새 8개를 더한다: FA=2, FB=0, FC=0, FD=0, FE=0, FF=0, FG=0, FH=2 (B4 표와 같은 값, 같은 DOPRI5 rtol 1e-10, atol 1e-13). 기존 8개 값과 반복 대상은 바꾸지 않는다.

나머지 기준값과 허용 오차는 바꾸지 않는다. 다른 테스트가 실패하면 구현을 고치고, 고칠 수 없으면 보고서의 "질문"에 적고 멈춘다.

## 단위 테스트 (`packages/NuriNetwork/test/modal_dog_clutch.jl`에 새 testset "10. 앞 멈춤에서 시작")

모델: 허브 관성 0.01 (ω_H0 지정), 링 관성 0.02, `ModalDogClutch` (포트 h, r, s), 질량 0.5 kg (`initial_velocity_m_s` 지정), 상수 힘 원천. 기본 매개변수 gap 0.003, h 0.01, b_e 100, v_tol 0.1, f_tol 0.001. 풀이기는 DOPRI5 rtol 1e-12, atol 1e-15, t_end 0.005, `n_steps` 100 (따로 적지 않으면). `edge_nuri.jl`의 `front_system`과 같다.

1. 떼는 속도 (해석해): X0 = 0.013, F = −50 N. 링은 잠김 상태로 자유롭게 움직인다 (u > gap): m v′ = F − b_e v, v(0) = −v_tol. 해:
   x(t) = x0 + (F/b_e) t + (v0 − F/b_e)(m/b_e)(1 − e^(−b_e t/m)), x0 = gap + h, v0 = −0.1.
   기록 X와 해의 차이 ≤ 1e-12 m (측정 4.2e-16). 두 번째 기록 (t = 5e-5 s) X는 v0 = 0 해보다 4e-6 m 넘게 작다 (측정 5.0e-6).
2. 접촉에 머묾: X0 = 0.013, F = +50 N, t_end 0.05. 모든 기록 X == 0.013 (처음 값, 떼지 않으므로 위치 맞춤이 없다)이고 사건 0개.
3. f_tol 문턱: `force_tolerance_N=100`, F = −50 N → 모든 기록 X == 0.013. `force_tolerance_N=40`, F = −50 N → 1번처럼 뗀다 (t = 0.005 X가 1번 해와 1e-12 안).
4. v_tol 0: `velocity_tolerance_m_s=0`, F = −50 N → v0 = 0 해 (1번 식에서 v0 = 0)와 1e-12 안.
5. 방향 negative: `direction=:negative`, X0 = −0.013, F = +50 N → X = −(1번 해)와 1e-12 안.
6. 허용 범위: gap + h = 0.003 + 0.01을 front라 하면 X0 = `prevfloat(front, 2)`는 1번과 같이 떼고 (t = 5e-5 기록이 1e-12 안), X0 = `prevfloat(front, 3)`은 자유 (v0 = 0 해와 1e-12 안).
7. 경계 안: X0 = 0.012999, F = −50 N → v0 = 0 해 (x0 = 0.012999)와 1e-12 안 (u > gap인 0.005 s까지).
8. 시작 링 속도: X0 = front, 질량 처음 속도 +0.05, F = 0 → 모든 기록 X ≤ front + 1e-15 (규칙 5가 멈춤). 처음 속도 −0.05, F = 0 → 링이 멀어진다 (끝 X < front − 1e-4).
9. 시작 속도 차: ω_H0 0.3 (|Δω| ≤ w), X0 = front, F = +50 N → 잠김 충격 뒤 두 관성 속도가 각운동량 보존 값 0.01 · 0.3 / 0.03 = 0.1 rad/s (1e-12 안), X는 front에 머문다.
10. 희소와 조밀: 1번 모델을 `linear_solver=:sparse`와 `:dense`로 풀면 X 차이 ≤ 1e-12 m.
11. CLI: 1번 모델을 케이스 TOML (기존 testset 9의 `modal_case_from_text` 형식)로 만들어 `run_case` 결과가 API 결과와 `==`.

## 벤치마크

`benchmarks/bench_modal_dog_clutch.jl` B4 (검은 상자 시험) `cases`에 8줄을 더한다. 한계는 측정 최대 (DOPRI5와 BDF)의 3배를 유효 숫자 1개로 올림이고, 토크는 1e-14, X와 ω는 1e-12보다 작게 하지 않는다 (기존 규칙):

| 이름 | 토크 한계 | X 한계 [m] | ω 한계 | 사건 수 | 뺀 기록 수 |
|---|---|---|---|---|---|
| FA | 1e-14 | 7e-12 | 1e-12 | 2 | 0 |
| FB | 1e-14 | 4e-12 | 1e-12 | 0 | 0 |
| FC | 1e-14 | 1e-12 | 1e-12 | 0 | 0 |
| FD | 1e-14 | 1e-12 | 1e-12 | 0 | 0 |
| FE | 1e-14 | 5e-12 | 1e-12 | 0 | 0 |
| FF | 1e-14 | 5e-12 | 1e-12 | 0 | 0 |
| FG | 1e-14 | 5e-12 | 1e-12 | 0 | 0 |
| FH | 1e-14 | 2e-11 | 1e-12 | 2 | 0 |

`benchmarks/bench_synchronizer.jl` B4 (처음 상태 시험) `cases`에 `("SI2", 2e-8, (16, 17))`를 더한다 (측정 5.7e-10, 4.9e-9. BDF의 3배를 올림). 주석의 시험 개수 (7개 → 8개)를 고친다.

## 속도

- 바뀐 코드는 시작의 결합 충격 한 번에서만 비교 두 개를 더한다. 속도 측정은 하지 않는다.

## 허용 의존성

새 의존성 없음.

## 합격 기준

1. 단위 테스트 1~11 통과. 루트 `Pkg.test()` 통과.
2. 벤치마크 모두 통과 (새 FA~FH, SI2 포함).
3. CLI 예제 출력이 바뀌지 않는다 (`examples/` 중 앞 멈춤에서 시작하는 예제가 없다). 바뀌면 보고서에 적는다.

## 범위 밖

- 시작 속도 차가 w보다 큰데 링이 결합 위치에서 시작하는 경우: Simscape는 초기화 충돌 경고와 함께 두 속도를 평균한다 (시험 FW, 040의 U3, U4). Nuri는 040대로 막힘으로 시작한다.
- 시작 링 속도가 0이 아닌 앞 멈춤 시작 (rate > 0이면 규칙 5가 충돌로 접촉시킨다. Simscape 비교 없음).
- 뒤 멈춤 시작은 040 `initial_mode`가 이미 처리한다 (바꾸지 않는다).
- 045 문제 2.2, 2.3.

## 결정 이유

| 결정 | 이유 | 과거 사례 |
|---|---|---|
| 앞 접촉에서 시작 | Simscape 시험 F0, FN, FN5, FP, FT, VT0, NEG, G5와 모두 맞는다 (3e-13 m 안). 멈춤 위치에 놓인 링은 멈춤에 닿아 있다 | 040 뒤 멈춤 시작 (`initial_mode`) |
| 규칙 1 (잠김 충격)에서 모드를 정함 | 앞 멈춤은 잠김일 때만 있다. 잠김은 시작 모드 정리의 충격에서 정해지므로 그 자리에서 앞 접촉을 함께 고른다. 새 감시 함수나 모드가 필요 없다 | 040 규칙 1 |
| 2 ulp 허용 범위 (Simscape는 0) | Simscape에서 13 mm와 0.013 m 입력이 다른 결과 (0.17 mm)를 낸다. 반올림 한두 칸으로 물리 결과가 바뀌면 안 된다. 2 ulp는 gap + h 계산과 단위 곱의 반올림을 덮고, Simscape 시험 E14 (1e-17 m 안쪽, 자유)와 FIN과는 그대로 맞는다 | 040 규칙 4~7의 위치 맞춤 (반올림 −4e-19로 다시 닿음) |
| rate == 0일 때만 | rate > 0은 규칙 5 (충돌)가, rate < 0은 자유가 맞다. 접촉 모드는 v_S = 0을 강제하므로 속도가 있는 링을 바로 접촉에 넣으면 상태와 모순된다 | `edge_nuri.jl` |
| SI2를 벤치마크에 더함 | 046에서 이 결함 때문에 뺐다 | 046 문제 0.4 |
