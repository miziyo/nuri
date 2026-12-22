# 310o 다상·선형·dq0·단상 PMSM

| Simscape 블록 | Nuri | 포트 |
|---|---|---|
| PMSM (Five-Phase) | `PMSMFivePhase` | a~e, R, C, [n] (개방 끝: a1~e1, a2~e2, R, C) |
| PMSM (Four-Phase) | `PMSMFourPhase` | a~d, R, C, [n] (개방 끝: a1~d1, a2~d2, R, C) |
| PMSM (Six-Phase) | `PMSMSixPhase` | a, b, c, x, y, z, R, C, [n1, n2] |
| PMLSM | `PMLSM` | a, b, c, R, C (병진), [n] (개방 끝: a1, b1, c1, a2, b2, c2, R, C) |
| PMSM (DQ0) | `PMSMDQ0` | d, q, [0], R, C |
| PMSM (Single-Phase) | `PMSMSinglePhase` | +, −, R, C |

## 식 출처

MathWorks 문서 (pmsmfivephase, pmsmfourphase, pmsmsixphase, pmlsm, pmsmdq0, pmsmsinglephase). ee_lib 원본은 암호화되어 있다.

## 식

다상 기계는 공통 부품 `EEMultiphasePMSM`이다. 상 k의 자축 α_k, ψ_k = ψm cos(θ_e − α_k), θ_e = N θ_r + 오프셋
(d축 0, q축 −π/2). 변환 행은 회전 짝 (2/M)[cos(θ_e − hα_k); −sin(θ_e − hα_k)]과 고정 행이다.

- dq: L_d dj_d/dt = v_d − R_s j_d + Nω L_q j_q, L_q dj_q/dt = v_q − R_s j_q − Nω (L_d j_d + ψm).
- 나머지 행: L_r dj_r/dt = v_r − R_s j_r. 5상 xy (h = 3, L_x = L_d, L_y = L_q), 4상 x (L = (L_d + L_q)/2),
  6상 z1·z2 (L_0), 영상 (L_0).
- T_e = (M/2) N [j_q (L_d j_d + ψm) − j_d j_q L_q], J dω/dt = T_e − Bω + τ.
- L_s, L_m, M_s 매개변수화: 3상 L_s + M_s ± 1.5 L_m, L_s − 2M_s. 4상 ± 2 L_m, L_s − 3M_s. 5상 ± 2.5 L_m, L_s − 4M_s.
  6상 L_s + 4M_s ± 3 L_m, L_s − 2M_s.
- PMLSM: N_p = π/τ, 위치 x, 선속도 v, 힘 F = (3/2) N_p [...], 질량 M. 비직교 Park 변환.
- DQ0: 포트 전압이 v_d, v_q, v_0, 포트 전류가 i_d, i_q, i_0. 식은 3상 PMSM dq0 식.
- 단상: L di/dt = v − R i − k_e ω sin θ_e, T_e = p ψm i sin θ_e, θ_e = p θ_r + θ_s.

## 시험 모델 (`benchmarks/lib_electrical/pmsm_multiphase_fixtures.jl`)

F1 5상 별 (영상 포함), F2 5상 별꼴 (L_s·L_m·M_s, q축), F3 4상 십자 (영상 제외), F4 4상 사각, F5 6상 두 별,
F6 PMLSM, D1 DQ0 (직류 v_d, v_q, 사인 v_0), S1 단상 기본값 (관성 1e-3). 다상은 상 a에 1 Ω 직렬 저항 (불평형).

## 합격 기준

- DOPRI5와 BDF (rtol 1e-10)가 따로 쓴 기준해 (rtol 1e-12)와 상대 오차 1e-8 안.
- PMLSM (N_p = N, 질량 = J)이 3상 PMSM과 같은 결과 (rtol 1e-8).
- 케이스 파일 type 6개 등록.
