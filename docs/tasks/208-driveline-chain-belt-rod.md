# 208 Chain Drive, Belt Drive, Rod

`.ssc` (PC 원본, 저장소에 올리지 않음)를 따른다. 새 파일 `lib_driveline/chain_belt.jl`.

- `IdealWrapLink`: 장력 F가 내부 미지수. r_A ω_A − s r_B ω_B = 0, q_A = −F r_A + b_A ω_A, q_B = s F r_B + b_B ω_B.
- Chain Drive `:ideal` (s = +1, r_A 0.08, r_B 0.04, 축 점성 0.001), `:flexible` (늘음 x 상태, 처짐 0.05 m,
  k 1e5, c 5, 처짐 경계는 모드 사건).
- Belt Drive 이상 벨트 (`:open` s = +1, `:crossed` s = −1, r_A 0.15, r_B 0.3, b_B 0.001, 관성 선택).
- Rod: 질량 n + 1개와 스프링 n k, 감쇠 c = 2ζ√(k m / 2) 사슬, 형상 매개변수화, 끝 점성 (`GroundViscous`).

## 미룸

- 마찰 벨트 (평·V 벨트, 캡스턴 식), Belt Pulley 단독 블록 (보호 `.sscp`라 식 일부 미확인), 체인 끊어짐.

## 시험

- 단위 `test/lib_driveline/drives.jl`, 벤치 K1~K4 (`bench_drives.jl`).
