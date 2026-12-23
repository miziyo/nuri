# 312b: Induction Machine (Single-Phase)

## 범위
- `InductionMachineSinglePhase` (`src/lib_electrical/induction_machine_single_phase.jl`), SI 매개변수, 형식 4가지
  (`winding_type`: 분상, 기동 용량, 기동·운전 용량, 주·보조 권선 따로). 관성·감쇠는 블록 안.

## 식 (문서)
- 고정자 좌표 q축 = 주 권선, d축 = 보조 권선, 회전자는 주 권선으로 환산 (a = 보조/주 권수비). 식은 docstring.
- 기동 가지 (가정, 문서 그림): 보조 권선 + 직렬 (R_s, C_s)가 주 권선과 병렬, ω_m > 0.8 × 2π f/p에서 끊김 (다시 붙지 않음).
  기동·운전 용량은 끊긴 뒤 (R_r, C_r) 가지. 끊길 때 회전자 자속 ψ'_dr는 이어진다 (자속 상태). 문서의 용량 식에 있는
  ω_r는 pu 식의 기준 각속도로 읽고 SI에서는 dv_C/dt = i_ds/C로 썼다.

## 기준해
- U1 (주·보조 권선 90° 전원), U2 (기동·운전 용량), U3 (분상). 권선 전류 상태 식, 전환 시각 이분법.
  Nuri 대 기준해 1.8e-9 이하.

## 미룸
- Per-unit 매개변수, 열 포트, pu 출력. Simscape 측정 (전환 규칙, 끊길 때 자속 연속, 용량 식) PC 대기.
