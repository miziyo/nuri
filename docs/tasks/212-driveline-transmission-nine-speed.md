# 212 Transmission (기어 선택), 9-Speed 변속기

보호 `.sscp` 블록. 문서 식과 PC MATLAB 탐침 (2026-12-22)을 따른다.

- Transmission (Gears) `GearTransmission`: 포트 (B, F), 입력 G. 기어 k = round(clamp(G, −1, N)). 이상 기어 뒤 F 쪽
  마찰 클러치. 내부 미지수 τ_c. q_B = τ_c / r_k, q_F = −τ_c. 고착 ω_B / r_k = ω_F (|τ_c| ≤ 2000 N·m), 미끄럼
  τ_c = ±1000 N·m, 중립 τ_c = 0. 기어가 바뀌면 미끄럼으로 들어가고 S가 0을 지나면 고착한다.
- 9-Speed `NineSpeedTransmission`: 유성 기어 4개 (86/42, 133/91, 110/42, 110/42), 원뿔 클러치 B, E, 브레이크 C, D,
  도그 클러치 A, F, 관성 0.01 kg·m² 둘. 기존 변속기 틀 (`build_transmission`)을 쓴다.
- 도그 클러치 A, F: 탐침 결과 9단 안에서는 마찰 근사 모델 (PS 위치 연결)이다. 위치 x = 0.01 y [m],
  미끄럼 한계 tK = 1000 (x − 6 mm) / 7 mm. 고착 한계는 1.1 tK로 가정했다 (탐침에서 확인 안 함).

## 미룸

- Transmission의 효율·점성 손실, 시간 전환 모델, 열 포트. 9단 도그 클러치의 맞물림 이빨 기하 (backlash).

## 시험

- 단위 `test/lib_driveline/probe_fixes.jl` 212 절.
- 벤치 C7 (`bench_couplings`, 1 → 2 → 중립 → 후진, 미끄럼 뒤 고착 시각을 닫힌 꼴로 푼 기준해).
- 벤치 T7 (`bench_transmissions`, 1, 2, 5, 9단, 후진 기어비를 Willis 식과 비교).
