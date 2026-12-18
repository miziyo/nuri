# 207a Limited-Slip Differential

`.ssc` (PC 원본, 저장소에 올리지 않음)를 따라 차동 기어와 S1–S2 사이 마찰 클러치를 병렬로 둔다.

- 기어: 기존 `Differential` 그대로 (ω_D = ± cd (ω_S1 + ω_S2) / 2, cd 기본 4).
- 클러치: 수직력 N = F_preload nS (기본 300 N × 4), 용량 N r (r 0.13 m → 156 N·m).
  운동 마찰 μ_k는 미끄럼 속도 |ω_S1 − ω_S2|의 표 ([0, 100, 1000] rad/s → [0.3, 0.22, 0.19], 선형 외삽).
  정지 마찰 μ_s 0.35. 새 부품 `SlipSpeedFriction` (FrictionClutch 핵심을 쓰고 μ_k 기울기를 야코비안에 더함).
- 미룸: 온도 마찰 모델 (`friction_model=:temperature`, 열 포트).

## 시험

- 단위: 포트, 부품 목록, 용량, μ_k 값과 기울기, 매개변수 검사.
- 벤치 C5: 토크 50 N·m → 차동 → 두 바퀴 (감쇠 0.1, 5). 잠김 구간은 닫힌 해, 풀리는 시각도 닫힌 꼴,
  미끄럼 구간은 손으로 세운 2자유도 식 (DOPRI5 rtol 1e-12).
