# 310b Electrical 3상 동기 기계 (PMSM, Synchronous Reluctance Machine)

| Simscape 블록 | Nuri | 포트 |
|---|---|---|
| PMSM | `PMSM` | a, b, c, R, C (+ n: Y 권선 + 영상 포함) |
| Synchronous Reluctance Machine | `SynchronousReluctanceMachine` | 같음 |

## 식 (MathWorks 문서)

- θ_e = N θ_r + 오프셋 (d축 정의 0, q축 정의 −π/2). 원래의 비직교 Park 변환 (2/3 배, 영상 행 1/2).
- L_d di_d/dt = v_d − R_s i_d + N ω L_q i_q, L_q di_q/dt = v_q − R_s i_q − N ω (L_d i_d + ψm), L_0 di_0/dt = v_0 − R_s i_0.
- T_e = (3/2) N [i_q (L_d i_d + ψm) − i_d i_q L_q], J dω/dt = T_e − B ω + τ.
- L_d = L_s + M_s + (3/2) L_m, L_q = L_s + M_s − (3/2) L_m, L_0 = L_s − 2 M_s. ψm = k_t/N = k_e/N.
- Synchronous Reluctance Machine은 ψm = 0이다.

## 가정 (문서에 없음)

- 델타 권선: 권선 a는 a→b, b는 b→c, c는 c→a 사이. 영상 전류는 권선 고리를 돌고 v_0 = 0이다.
- Y 권선 + 영상 제외: 중성점이 떠 있고 i_0 = 0이다.
- 처음 조건은 i_d, i_q, i_0, ω, θ_r로 준다.
- PMSM Ls·Lm·Ms 기본값: 문서 값 (L_m = −0.0002 H)은 L_d < 0을 만들므로 L_m = −2e-5 H를 쓴다.

빠진 선택지: 표 (Tabulated) L_d·L_q·PM, 철손, 열 포트, 개방 끝 (Open-end) 권선, 합성 3상 포트.

## 시험 모델 (`benchmarks/lib_electrical/synchronous_machines_fixtures.jl`)

M1 PMSM Y+영상 (불평형 공급), M2 PMSM Y 영상 제외 (토크 상수, q축), M3 PMSM 델타 (Ls·Lm·Ms), M4 SynRM.
기준해는 문서의 abc 인덕턴스 행렬 L(θ_e)와 공동 에너지 토크로 따로 쓴 식이다 (DOPRI5 rtol 1e-12).

## 합격 기준

- DOPRI5와 BDF (rtol 1e-10)가 기준해와 상대 오차 1e-8 안.
- 단위 시험: 인덕턴스 변환, 자속 매개변수화, 포트 수, 검사, 등록, 기준해.
