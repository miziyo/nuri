# 208 Chain Drive, Belt Drive, Rod, Battery, Motor & Drive, Crankshaft

`.ssc` (PC 원본, 저장소에 올리지 않음)를 따른다. 새 파일 `lib_driveline/chain_belt.jl`.

- `IdealWrapLink`: 장력 F가 내부 미지수. r_A ω_A − s r_B ω_B = 0, q_A = −F r_A + b_A ω_A, q_B = s F r_B + b_B ω_B.
- Chain Drive `:ideal` (s = +1, r_A 0.08, r_B 0.04, 축 점성 0.001), `:flexible` (늘음 x 상태, 처짐 0.05 m,
  k 1e5, c 5, 처짐 경계는 모드 사건).
- Belt Drive 이상 벨트 (`:open` s = +1, `:crossed` s = −1, r_A 0.15, r_B 0.3, b_B 0.001, 관성 선택).
- Battery (System-Level) `SystemLevelBattery`: v = V(q) + R₁ i, 무한 용량 (V₀ 12 V, R₁ 2 Ω) 또는
  유한 용량 V = V₀ SOC / (1 − β (1 − SOC)) (`.sscp`라 문서 식, 새 파일 `battery.jl`).
- Motor & Drive (System Level) `MotorDrive`: 토크 τ가 상태, dτ/dt = (sat(τ_ref) − τ) / T_c,
  한계 min(τ_max, P_max / |ω|), P_elec = ω τ + k τ², i = P_elec / v (`.sscp`라 문서 식, 1차 지연 꼴은 추정).
- Crankshaft `Crankshaft`: 크랭크 각 상태, τ = P / ω (ω < 0.1에서 선형 이음), 실린더별 크랭크 위치 출력
  (4기통 1-3-4-2). 평균 일률 표본 출력은 미룸. 새 파일 `crankshaft.jl`.
- Rod: 질량 n + 1개와 스프링 n k, 감쇠 c = 2ζ√(k m / 2) 사슬, 형상 매개변수화, 끝 점성 (`GroundViscous`).

## 미룸

- 마찰 벨트 (평·V 벨트, 캡스턴 식), Belt Pulley 단독 블록 (보호 `.sscp`라 식 일부 미확인), 체인 끊어짐, 전지 자가 방전·열 포트.

## 시험

- 단위 `test/lib_driveline/drives.jl`, 벤치 K1~K7 (`bench_drives.jl`).
