# 312j 보고: D Flip-Flop Simscape 전환 규칙

- 173 S1·S2 Simscape 대비 0.98 → 8.9e-7 (DOPRI5, BDF 같음, 한계 1e-5 그대로). 기준해 대비 DOPRI5 8.8e-11, BDF 6.9e-10.
- PC 탐침 39개 (40개 가운데 1개 뺌): 기준해–Simscape 최대 1.5e-7, Nuri–기준해 최대 1.3e-10.
- 단위 시험 55/55.
- 겪은 문제:
  - 처음 구현은 PC 보고의 규칙대로였는데 rising_sine_VIL1, new2가 틀렸다. PC가 빠진 조건 (에지 뒤 기다리는 동안 같은
    방향 클록 사건 없음)을 찾아 보고서와 스크립트를 고쳤다.
  - 기본 유지 시간을 0으로 두면 Q가 5 ns 일찍 바뀌어 4.9e-3 틀렸다. 기록에 맞추면 5 ns다.
  - 시작 기록에서 클록 올라감 감시 함수가 먼저 처리되어 t = 0을 활성 에지로 보았다 → 시작에는 시작 감시 함수만 양수.
  - 에지 직후 되돌아옴이 잘못 잡혔다 → 되돌아옴에 1e-6 V 여유.
  - 문턱을 1.3 µs만 넘는 D 사건을 DOPRI5가 한 걸음에 넘어 놓쳤다 → 시험 최대 걸음 0.5 µs.
- 남은 차이: Passive Harmonic Filter 1e-4, Accelerometer, Piezo Bender (comparison_coverage STILL_DIFFERENT).
