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
