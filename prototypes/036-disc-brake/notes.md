# 036 준비 메모 — Simscape Driveline Disc Brake

출처: MathWorks 문서 `sdl/ref/discbrake.html` (R2026b, 2026-12-02 읽음). 소스 `disc_brake.sscp`는 암호화되어 있다. 문서에 없는 부분은 Simscape 검은 상자 시험으로 정한다.

## 문서에 있는 것

- 포트: P (물리 신호, 압력, 문서 단위 bar), S (회전, 축). 열 포트 H와 고장은 범위 밖.
- R_m = 평균 패드 반지름 (매개변수 r_mean, 기본 150 mm). 문서의 R_m = (R_o + R_i)/2는 설명용이다.
- 운동 (Ω ≠ 0): T = μ_k P π D_b² R_m N / 4.
- 정지 (Ω = 0): 외부 토크와 같고 최대 μ_s P π D_b² R_m N / 4.
- 젖은 브레이크: T_wet = T + k_v Ω.
- 매개변수 (기본값): r_mean 150 mm, bore D_b 10 mm, n_pads N 2, mu_static 0.9, mu_coulomb 0.7 (μ_s > μ_k > 0), brkwy_vel 0.1 rad/s, visc_coef 0 N·m·s/rad.
- 초기 조건 매개변수 없음.

## 문서에 없는 것 (검은 상자 시험으로 정한다)

1. 정지·운동 전환 법칙: breakaway 속도의 쓰임 (tanh, Stribeck 꼭짓점, 모드 전환 중 무엇인가).
2. 압력 단위: 신호 단위를 Pa로 주면 bar 변환이 필요한가.
3. P < 0일 때.
4. 토크 부호 (S에서 부품으로 흐르는 토크).

## 남은 묶음 3 블록 (문서 요약, 2026-12-02)

- Dog Clutch: 네 모델 (Two-mode, 마찰 근사, 백래시 동역학, 모드 동역학). 식은 백래시 모델의 토크와 치면 마찰만 문서에 있다.
- Rotational Detent, Translational Detent: 토크·힘 곡선 식이 문서에 없다 (그림뿐). 표 방식은 식이 분명하다.
- Synchronizer, Double-Sided Synchronizer: 소스 공개. Dog Clutch, Cone Clutch, Translational Detent의 조립.

## 검은 상자 시험 결과 (2026-12-02, `disc_sweep` 시험: 각속도 원천으로 ω를 −1 → 1 rad/s로 10 s 동안 바꾸고 토크 센서로 잼)

- 법칙은 Simscape Rotational Friction과 같은 Stribeck 식이다 (Nuri 030 `RotationalFriction`과 같다):
  τ = k_v ω + √(2e) (T_brk − T_C) exp(−r²) r + T_C tanh(ω/ω_C), r = ω/ω_St, ω_St = √2 ω_brk, ω_C = ω_brk/10,
  T_brk = μ_s P⁺ A R_m N, T_C = μ_k P⁺ A R_m N, A = π D_b²/4, P⁺ = max(P, 0) [Pa].
- 확인한 시험 (모두 식과 최대 차이 5e-13 이하):
  1. 기본값, P = 10 bar: 운동 토크 16.4934 N·m, ω_brk = 0.1에서 최대 21.2058 = T_brk. 차이 5.3e-14.
  2. P = 1e6 Pa: 1과 같다 (신호 단위는 Simscape가 바꾼다. Nuri 입력은 Pa).
  3. P = 3 bar: 비례한다 (차이 7e-15).
  4. P = −5 bar: 토크 0 (P⁺).
  5. 기본값이 아닌 값 (R_m 120 mm, D_b 15 mm, N 4, μ_s 0.5, μ_k 0.4, ω_brk 0.25, k_v 0.3): 차이 4.3e-13.
- 부호: 토크 센서 (원천 → 센서 → 브레이크)가 ω > 0에서 양수다. 축에는 −τ, 033 브레이크와 같다.
- 모드와 감시 함수가 없다. P = 0의 꺾임은 033 1.5처럼 감시 함수를 두지 않는다.
- 시험 모델 R1, R2 (`disc_prototype.jl`, `simscape_disc_brake.m`): 시제품 대 Simscape R1 3.9e-10, R2 5.5e-9. R2는 P < 0 구간에서도 점성 항이 남는다 (맞음).
- 기준해 (`reference.jl`, 800/1600/3200걸음): 외삽 두 단계 차이 R1 9.3e-17, R2 5.4e-18. Simscape 대 기준해 R1 4.2e-10, R2 5.5e-9.
- 희소·조밀: R1은 비선형 Newton 때문에 DOPRI5 9.0e-8, BDF 1e-8 5.8e-7 (033 1.4와 같은 원인). R2는 DOPRI5 1.2e-12. 예제는 R2, DOPRI5.
