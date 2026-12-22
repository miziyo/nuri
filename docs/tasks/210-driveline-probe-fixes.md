# 210 Torque Converter 두 모드, Air Spring 표 모델 (MATLAB 탐침으로 고침)

보호 `.sscp` 블록의 식을 PC MATLAB 탐침 (2026-12-22, 결과는 PC `local/probes_sdl/`)으로 확인하고 고친다.

- Torque Converter: Simscape 기본 역구동 모델 two-mode를 `TwoModeTorqueConverter`로 더한다 (기존 `TorqueConverter`는
  continuous K 모델로 남긴다). 구동 τ_I = CF_drive(ω_T/ω_I) ω_I², τ_T = −TR τ_I. 역구동 τ_T = CF_coast(ω_I/ω_T) ω_T²,
  τ_I = −τ_T. 전환 ω_T > ω_I + Δω (→ 역구동), ω_T < ω_I − Δω (→ 구동). 기본 표는 Simscape 기본값 (rpm 단위 CF).
- Air Spring: 지어낸 폴리트로프 모델을 Simscape 하중 매개변수화로 바꾼다. h = h₀ + (x_R − x_C),
  f(R → C) = −F_load(h) + c(h)(v_R − v_C), 매끄러운 보간 (`SmoothCurve`).

## 미룸

- Torque Converter 록업 클러치, 댐퍼·관성 선택, continuous 모델의 지연. Air Spring 강성 매개변수화, 행정 끝 멈춤.

## 시험

- 단위 `test/lib_driveline/probe_fixes.jl` (탐침 값), `ropes_springs.jl` (공기 스프링 탐침 값).
- 벤치 C6 (`bench_couplings.jl`, 역구동 → 구동 전환), R3 (`bench_ropes_springs.jl`, 새 공기 스프링).
