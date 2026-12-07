# 049 — 마찰 한계가 0인 동안 미끄럼 방향을 따라가지 않기

먼저 `AGENTS.md`, `ROADMAP.md`의 "2단계 작업" 표, `docs/problems/045-double-synchronizer.md` (문제 2.2, 2.3)를 읽는다. 참고:

- `prototypes/049-boundary-events/notes.md`: 조사 경위, 분류, 버린 방법 (수정 A, C)과 측정 숫자.
- `prototypes/049-boundary-events/experiment_fix_b.patch`: 검수 에이전트의 시험 고침. 이 명세의 수정 B다. 패치 안의 `CONE_BAND_FLOOR`, `CONE_FIX_B`, `DOG_FIX_B`, `leave_band`는 시험용 스위치이므로 옮기지 않는다.
- `prototypes/049-boundary-events/count_all.jl`, `seqdiff.jl`, `sparse_dense.jl`: 측정 스크립트.

시제품은 코드 규칙을 따르지 않는다. 동작은 이 명세의 글을 따른다.

## 목표

원뿔 클러치 (`ConeClutch{:conserving}`)와 마찰 도그 클러치 (`FrictionDogClutch`)는 마찰 한계가 0인 연결 상태에서도 미끄럼 감시 함수로 미끄럼 방향을 따라간다.
한계가 0이면 미끄럼 토크 ±tK = 0이라 방향은 결과에 영향이 없다. 그런데 미끄럼이 반올림 수준이면 그 부호가 풀이 방법마다 다르게 0을 지나 쓸모없는 사건이 생긴다.
한계가 0인 동안 미끄럼 감시 함수를 끄고, 마찰이 생기는 순간에 미끄럼 부호로 방향을 한 번 정한다.

## 배경 (rtol 1e-10, atol 1e-13, DOPRI5, BDF, NDF의 사건 수)

| 모델 | 지금 | 고친 뒤 |
|---|---|---|
| SY1 | 47, 47, 47 | 46, 46, 46 |
| SY2 | 55, 55, 55 | 53, 53, 53 |
| SY3 | 29, 30, 45 | 29, 30, 44 |
| SY4 | 44, 45, 44 | 44, 44, 44 |
| SY5 | 30, 30, 31 | 30, 30, 30 |
| SY6 | 12, 12, 12 | 12, 12, 12 |
| DS1 | 50, 51, 50 | 49, 49, 49 |
| DS2 | 63, 63, 63 | 58, 58, 58 |
| DS3 | 51, 50, 50 | 50, 50, 50 |

- 희소와 조밀 선형 풀이의 사건 수 (DOPRI5 rtol 1e-10)가 9개 모델 모두 같아진다 (지금 SY3 30 대 29, DS3 52 대 51).
- 기준 오차는 rtol 1e-6, 1e-8, 1e-10, 1e-13에서 같은 크기다 (notes.md 4절).
- SY3에 남는 차이는 링이 뒤 멈춤에 힘 없이 붙어 쉬는 경우다 (notes.md 2절 분류 1). 이 작업에서 고치지 않는다.

## 구현할 것

### 원뿔 클러치 (`packages/NuriNetwork/src/cone_clutch.jl`)

마찰 한계가 0인 연결 모드는 l ≠ 2 (l = −1 뒤 멈춤, 0 빈 구간, 1 N < N_min 링 접촉)다 (`cone_torque_limits`).

1. `cone_clutch_guards`: l ≠ 2이고 c = 1 또는 −1이면 감시 함수 3, 4, 5가 모두 −1이다. 그 밖은 지금과 같다 (c = 0 잠김, c = 2 자유, c = 3 시험, l = 2의 미끄럼은 바꾸지 않는다).
2. `next_mode`의 연결 감시 함수 (guard 1, 2) 경로: 새 연결 모드가 2이고 옛 연결 모드가 2가 아니고 c = ±1이면,
   - |S| ≤ 1e-12 max(|ω_B|, |ω_F|, 1)이면 c = 0 (지금 규칙),
   - 그 밖에는 S > 0이면 c = 1, 아니면 c = −1 (새 규칙. 지금은 옛 c를 그대로 둔다).
   S = `clutch_slip(component, point, view)`이고 부호의 뜻은 `cone_settled_clutch_mode`와 같다.
3. 연결 모드가 2로 바뀌는 다른 경로가 있으면 같은 규칙을 쓴다. 검수 에이전트가 찾은 경로는 2번뿐이다.
4. 주석과 docstring (`cone_clutch_guards` 위 주석, `next_mode` docstring, 파일 머리의 감시 함수 설명)을 새 동작에 맞게 고친다. 왜 끄는지 (한계 0이면 방향이 결과에 영향이 없고, 반올림 미끄럼의 부호가 방법마다 다른 사건을 만든다)를 적는다.

### 마찰 도그 클러치 (`packages/NuriNetwork/src/friction_dog_clutch.jl`)

마찰 한계가 0인 zone은 1 (뒤 멈춤), 2 (물러남), 3 (반쯤)이다 (`friction_dog_limits`).

1. `friction_dog_clutch_guards`: zone ≤ 3이고 c = ±1이면 감시 함수 5, 6, 7이 모두 −1이다. 그 밖은 지금과 같다.
2. 마찰이 생기는 순간 (옛 zone ≤ 3, 새 zone ≥ 4)에 c = ±1이면 원뿔의 2번 규칙과 같이 정한다 (반올림 미끄럼이면 c = 0, 아니면 미끄럼 부호). 반올림 기준은 `friction_dog_small_slip`을 쓴다.
   - `next_mode`의 감시 함수 2 경로 (zone 3 → 4, 지금 035 규칙이 있는 곳).
   - `friction_dog_sync_zone`의 zone 맞춤 경로 (사건 점의 u로 zone을 3 이하에서 4 이상으로 옮길 때). 지금은 c를 그대로 두므로 미끄럼 감시가 꺼진 동안의 낡은 방향이 남을 수 있다.
3. 파일 머리 주석, `guards!` docstring, `next_mode` docstring을 고친다.

### 바꾸지 않는 것

- 위치 감시 함수와 반올림 띠 ε = 1e-12 gap (원뿔 연결 감시 함수 1, 2).
- `velocity_reset`, `mode_after_reset`, `settled_mode`.
- 일반 마찰 클러치 (`friction_clutches.jl`의 `FrictionClutch`). 한계가 입력 신호로 정해져 이 방법을 그대로 쓸 수 없다 (범위 밖).

## 기존 테스트 변경

사건 수만 바꾼다. 오차 한계는 바꾸지 않는다.

- `packages/NuriNetwork/test/cone_clutch.jl`
  - testset 4: K3 11 → 9, K4 6 → 5.
  - testset 6 (방향 대칭): `length(mirrored.events)` 11 → 9.
- `packages/NuriNetwork/test/synchronizer.jl`
  - testset 6: SY1 47 → 46, SY2 55 → 53, DS1 50 → 49, DS2 63 → 58, DS3 51 → 50.
  - testset 7: 사건 수 검사를 `<= 1`에서 `==`로 바꾼다 (희소와 조밀이 같다).
- `benchmarks/bench_cone.jl`: K3 11 → 9, K4 6 → 5.
- `benchmarks/bench_synchronizer.jl`
  - B3 사건 수: SY1 (46, 46, 46), SY2 (53, 53, 53), SY3 (29, 30, 44), SY4 (44, 44, 44), SY5 (30, 30, 30), SY6 (12, 12, 12), DS1 (49, 49, 49), DS2 (58, 58, 58), DS3 (50, 50, 50).
  - 세 방법 검사 표시: SY4, SY6은 `true`로 바꾼다. SY3만 `false`로 둔다.
  - B3 주석을 고친다: SY3만 링이 뒤 멈춤에 힘 없이 쉬어 NDF가 떠남과 닿음 사건 쌍을 더 내고, DOPRI5는 링 떠남을 힘 계단에서 처리해 하나 적다 (결과는 같다). SY4, SY6의 옛 차이는 049에서 없어졌다.
  - B4: SI1 (43, 43) → (37, 37), SI2 (16, 17) → (15, 15).

위 목록 밖의 기대값이 바뀌면 고치지 말고 보고서의 "질문"에 적고 멈춘다.

## 단위 테스트

`packages/NuriNetwork/test/cone_clutch.jl`에 testset "10. 한계 0의 미끄럼", `packages/NuriNetwork/test/friction_dog_clutch.jl`에 testset "10. 한계 0의 미끄럼"을 더한다. 점 (point)은 기존 테스트의 도우미나 작은 회로망으로 만든다.

원뿔:
1. l = −1, 0, 1 각각에서 c = 1과 c = −1의 감시 함수 3, 4, 5가 모두 −1이다.
2. l = 2, c = 1이면 감시 함수 3이 −S다 (지금과 같다). l = 0, c = 0이면 지금과 같은 (τ − tP, tM − τ, −1)이다.
3. `next_mode`로 l = 0 → 2 (guard 1, N ≥ N_min): c = 1에서 S < 0 (반올림보다 큼)이면 c = −1, S > 0이면 c = 1, |S|가 반올림 수준이면 c = 0.
4. l = 1 → 2 (guard 2)도 3번과 같은 규칙이다.
5. K3, K4 (DOPRI5 rtol 1e-10)의 모드 전환에 l ≠ 2에서 감시 함수 3의 사건이 없다 (`result.events`의 부품과 감시 함수 번호로 확인한다).

마찰 도그:
1. zone 1, 2, 3에서 c = ±1의 감시 함수 5, 6, 7이 모두 −1이다. zone 4에서는 지금 값이다.
2. `next_mode` 감시 함수 2로 zone 3 → 4: c = 1에서 S < 0이면 c = −1, S > 0이면 1, 반올림이면 0.
3. `friction_dog_sync_zone`이 zone을 3 이하에서 4 이상으로 옮길 때 2번과 같은 규칙을 쓴다.

## 벤치마크

새 벤치마크 줄은 없다. 위 "기존 테스트 변경"의 사건 수만 바뀌고 모든 오차 줄은 기존 한계 안이어야 한다.

## 속도

검수 에이전트가 원뿔과 Synchronizer 시간을 교대 측정한다. 사건이 줄어 느려지지 않을 것으로 본다.

## 허용 의존성

새 의존성 없음.

## 합격 기준

1. `Pkg.test()`와 `benchmarks/run.jl` 통과.
2. 위 사건 수 표와 같다. rtol 1e-10에서 SY3을 뺀 8개 모델의 세 방법 사건 수가 같다.
3. 희소와 조밀의 사건 수가 9개 모델 모두 같다.
4. 새 단위 테스트 통과.

## 범위 밖

- 분류 1 (링이 위치 경계에 힘 없이 쉼, 링 접촉 떠남 시각, DOPRI5 느슨한 허용 오차의 링 왕복). 위치 띠를 넓히는 방법은 정확도를 잃어 버렸다 (notes.md 3절, 5절).
- 일반 마찰 클러치 (`FrictionClutch`)와 그 밖의 클러치.

## 결정 이유

| 결정 | 이유 | 근거 |
|---|---|---|
| 한계 0 동안 미끄럼 감시를 끈다 | 미끄럼 토크가 0이라 방향이 결과에 영향이 없다. 반올림 미끄럼의 부호가 방법마다 다른 사건을 만든다 | SY5 NDF 0.28 s, DS1 BDF 0.61 s, SY4 BDF. 고친 뒤 기준 오차 그대로 (rtol 1e-13 포함) |
| 마찰이 생기는 순간 미끄럼 부호로 방향을 정한다 | 감시가 꺼진 동안 실제 미끄럼 방향이 바뀌었을 수 있다 | K4 3.21 s: 옛 c = +1, 실제 S < 0 → c = −1 |
| 위치 띠를 넓히지 않는다 | 띠가 접촉 위치를 옮겨 모델을 바꾼다 | 수정 A: SY1 1.0e-10 → 2.6e-9. 수정 C: K3 1.0e-11 → 3.3e-10 (한계 2e-11) |
