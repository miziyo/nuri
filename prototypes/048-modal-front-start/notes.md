# 048 준비 메모 — Modal Dog Clutch 링이 앞 멈춤에서 시작하는 경우 (046 문제 0.4)

## 결함

046 처음 상태 시험 SI2 (Synchronizer, dynamicmodal, locked, dog X0 = 15 mm = gap 5 + h 10, cone X0 3.2 mm, ω 10/10, 0.5 s −780 N):
Simscape와 Nuri 손 조립이 0.16 (X) 다르다. 처음 1 ms부터 다르다.

| t [s] | Simscape X1 [mm] | Nuri X1 [mm] |
|---|---|---|
| 0 | 15 | 15 |
| 0.001 | 14.9028 | 14.9976 |
| 0.1 | 14.1111 | (SI1 backlash처럼 14.90 근처) |

- Simscape X1은 처음 1 ms에 0.0972 mm 움직인다: 0.1 m/s = v_tol. 전체 이동 0.89 mm ≈ v_tol · m / b (1 mm).
- 14 mm에서 시작하면 (SI3) Nuri와 Simscape가 6.5e-10 안에서 맞는다.

## 가설

040 규칙 (docs/tasks/040-modal-dog-clutch.md 52, 97, 99, 114행):
- 앞 멈춤 접촉 (ring 3)으로 가는 규칙 5는 "ring 1, rot 1, 감시 2 (u − gap − h), rate > 0"이다.
- 앞 접촉을 떠나는 규칙 7은 링 속도를 −dir · v_tol로 되맞춘다.
- `initial_mode`는 back_stop이고 dir · X(0) ≤ 0이면 뒤 접촉 (ring 2)에서 시작한다. 앞 멈춤에는 같은 규칙이 없다.

SI2에서 링은 정확히 u = gap + h에서 시작하고, 힘은 링을 뒤로 당긴다 (cone 접촉 200 N이 detent 마찰로 슬리브를 끈다).
Nuri는 감시 2가 0이고 rate ≤ 0이라 링을 자유로 둔다 (떼는 충격 없음).
Simscape는 링을 앞 접촉에서 시작하고, 반력이 f_tol을 넘자 −v_tol로 떼는 것으로 보인다.

## 확인할 것 (MATLAB이 비면)

단독 Modal Dog Clutch (040 `modal_probe` 시험 모델) 시험:
1. X0 = gap + h (13 mm), Δω = 0, F = 0 → 링이 움직이는가?
2. X0 = gap + h, Δω = 0, F = −50 N (당김) → 처음 속도가 −v_tol인가?
3. X0 = gap + h, Δω = 0, F = +50 N (밂) → 접촉에 머무는가?
4. X0 = gap + h, Δω > w (5 rpm 넘음) → 결합하는가, 막히는가?
5. X0 = gap + h − 1e-6 (경계 바로 안) → 2와 다른가 (경계 시작만의 규칙인지)?
6. backlash와 clutch 모델도 X0 = gap + h에서 같은 시험 (SI1은 backlash에서 맞았다).

## Simscape 시험 결과 (2026-12-04, `front_probe.m`, `edge_probe.m`, 자료 `data/fp_*.csv`, `data/ep_*.csv`)

열: 시각, T, X, ω_H, ω_R, 질량 위치, 질량 속도. 기록 3001개.

| 시험 | 조건 | 처음 링 속도 | 결과 |
|---|---|---|---|
| F0 | 13 mm, 힘 0 | 0 | 머묾 |
| FN | 13 mm, −50 N | −0.1 | 뗌 |
| FN5 | 13 mm, −5 N | −0.1 | 뗌 |
| FP | 13 mm, +50 N | 0 | 머묾 |
| FW, FWN | Δω 1 rad/s (> w) | | 초기화 충돌 경고, 두 속도 평균 0.5 (040 U3, U4와 같음) |
| FIN | 12.999 mm, −50 N | 0 | 자유 |
| FMID | 12 mm, −50 N | 0 | 자유 |
| BN, CN | backlash, clutch 모델 13 mm, −50 N | 0 | 자유 |
| E9, E12, E14 | 13 mm − 1e-12, 1e-15, 1e-17 m | 0 | 자유 |
| EM | 0.013 m (단위 m) | 0 | **자유** |
| NEG | direction negative, −13 mm, +50 N | +0.1 | 뗌 (거울) |
| G5 | gap 5 mm, 15 mm | −0.1 | 뗌 |
| FT | f_tol 100 N, −50 N | 0 | 머묾 |
| VT0 | v_tol 0 | 0 | 0으로 뗌 |

- 가설 확인: Simscape는 dir · X0 ≥ gap + h이면 링을 앞 접촉에서 시작하고, 반력이 f_tol을 넘으면 −dir · v_tol로 뗀다.
- 비교는 실수 그대로다: 13 mm = 13 · 0.001 = 0.013000000000000001 = 0.003 + 0.01이라 접촉, 0.013 m는 1 ulp 작아서 자유.
- Nuri 시험 고침 (`experiment_front_start.patch`): 규칙 1 (잠김 충격)에서 u ≥ (gap + h) − 2 eps(gap + h)이고 rate == 0이면 (잠김, 앞 접촉)으로 간다. 2 ulp는 단위 입력 차이를 덮는다 (EM만 Simscape와 다르고, 의도한 차이다).
- `front_nuri.jl`: EM 빼고 모두 Simscape와 3e-13 m 안. `measure_front.jl` (FA~FH, 벤치마크): 고친 뒤 최대 3.4e-12, 지금 6.8e-4 ~ 2.8e-3. `measure_si2.jl`: SI2 0.164 → 5.7e-10 (DOPRI5), 4.9e-9 (BDF).
- `edge_nuri.jl`: prevfloat(front, 2)까지 접촉, 3부터 자유. 시작 속도 +0.05는 규칙 5로 멈춤, −0.05는 자유. Δω 0.3은 잠김 충격 뒤 접촉.
- `check_tests.jl`: 명세 단위 테스트 1~10의 측정값.
