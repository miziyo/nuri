# 310c Electrical 3상 유도 기계 (농형, 권선형)

| Simscape 블록 | Nuri | 포트 |
|---|---|---|
| Induction Machine Squirrel Cage | `InductionMachineSquirrelCage` | a1, b1, c1, a2, b2, c2, R, C |
| Induction Machine Wound Rotor | `InductionMachineWoundRotor` | 고정자 6, 회전자 a1r, b1r, c1r, a2r, b2r, c2r, R, C |

## 식 (MathWorks 문서)

문서 식은 정격 주파수 동기 좌표계의 per-unit 식이다:
v_ds = (1/ω_base) dψ_ds/dt − ω ψ_qs + R_s i_ds, 회전자 (ω − ω_r) 항, ψ_ds = L_ss i_ds + L_m i_dr,
ψ_dr = L_rr i_dr + L_m i_ds, L_ss = L_ls + L_m, L_rr = L_lr + L_m, T = ψ_ds i_qs − ψ_qs i_ds.
Nuri는 같은 식을 SI 정지 좌표계로 쓴다 (좌표계는 abc 값을 바꾸지 않는다). SI 토크는 (3/2) N (ψ_ds i_qs − ψ_qs i_ds)다.
이중 농형은 두 회전자 장이 같은 공극 자속 L_m을 나눈다.

## 가정 (문서에 없거나 문서가 모호함)

- 고정자 영상 자속 ψ_0s = L_0 i_0s (L_0 = X_0/ω_rated). 문서 식은 L_ss를 쓰지만 X_0 매개변수가 따로 있다.
- 권선형 회전자 영상 자속 ψ_0r = L_rr i_0r (문서 식 그대로). 저항은 R_r'.
- 기계에는 관성이 없다. 회전자 각속도는 R, C 포트 값이다.
- 처음 자속은 0이다 (flux 목표값 시작). 권선형 회전자각은 매개변수로 준다.
- 이중 농형 첫 장 기본값은 R_r1' 0.28 Ω, X_lr1' 0.82 Ω다.

빠진 선택지: per-unit 매개변수, 포화 (개방 회로 표), 열 포트, pu 출력, 부하 조류 시작, 합성 3상 포트.

## 시험 모델 (`benchmarks/lib_electrical/induction_machines_fixtures.jl`)

I1 농형 단일 장 델타 결선, I2 이중 농형 Y 접지 N 2, I3 영상 제외, I4 권선형 (회전자 1 Ω 접지). 모두 직입 기동이다.
기준해는 abc 좌표 권선 인덕턴스 행렬 L(θ_e)로 따로 쓴 식이다 (DOPRI5 rtol 1e-12).

## 합격 기준

- DOPRI5와 BDF (rtol 1e-10)가 기준해와 상대 오차 2e-8 안.
- 단위 시험: 자속 행렬, 기본값, 포트·상태 수, 검사, 등록, 기준해 (DOPRI5 1e-8).
