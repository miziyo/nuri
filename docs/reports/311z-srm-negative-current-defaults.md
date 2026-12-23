# 311z 보고: Switched Reluctance 음 전류 식, 전동기 기본값 (정확도 점검 170 반영)

- 정확도 점검 스레드의 Simscape R2026a 비교 (docs/problems/170-pc-motor-comparison.md, 커밋 45b216e7)에서
  Switched Reluctance S1~S3만 달랐다 (속도 58~98%). 원인: Simscape는 λ = λ_sat (1 − exp(−i f))를 음 전류에 그대로 쓴다.
- 고침: `SwitchedReluctanceMachine(; negative_current=:extend)` (기본, Simscape와 같음), `:mirror` (예전 홀함수 확장).
  기준해도 같은 식으로 바꿨다. Simscape 대 Nuri: DOPRI5 4.6e-10, BDF 9.5e-9 (한계 1e-7). SRM CSV 3개를 이 PR에 넣었다.
- 기본값을 Simscape R2026a에 맞췄다: SRM 관성 0.1 kg·m², 다상 SRM 회전자 극 6, PMSM L_d 0.19 mH·L_q 0.25 mH,
  Synchronous Reluctance 극쌍 4. 시험 모델은 값을 직접 지정해 결과는 그대로다.
- 남은 것: Universal Motor 기본 매개변수화는 Simscape에서 "직류 정격 전력"이다. Nuri에는 그 방식이 없어
  `:maximum_torque` 기본을 두었다 (식 확인 후 더함).
