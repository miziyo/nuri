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
