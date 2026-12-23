# 218 잡음 원천의 스펙트럼 밀도 입력과 CLI 등록

## PC 확인 (2026-12-22)

- Simscape 잡음 원천 4종의 매개변수는 sample_time (기본 1 ms), repeatability, user_seed뿐이다. 평균, 표준편차는 없다.
- 세기는 PS 입력 P (단측 전력 스펙트럼 밀도)다. 값은 평균 0 정규 분포이고 σ = √(P / (2 T_s))다
  (탐침: P 1, T_s 1 ms에서 σ 22.34, 22.27; P 4, T_s 10 ms에서 14.19).

## 구현

- 네 원천에 `spectral_density_input=true` 키워드를 넣었다. 켜면 입력 1개 (P)를 받고 n_k = √(max(P, 0) / (2 T_s)) ξ_k다.
  ξ_k는 기존 의사 난수 (씨앗과 구간 번호의 해시)라 Simscape와 같은 난수열은 아니다. 분포와 σ만 같다.
- 끄면 (기본값) 예전처럼 평균, 표준편차, 균등 분포를 직접 준다.
- CLI 등록: torque_noise_source, force_noise_source, rotational_velocity_noise_source,
  translational_velocity_noise_source. 키 sample_time (기본 1 ms), user_seed. 스펙트럼 입력이 켜진다.

## 시험

- 단위 `probe_fixes.jl` 218 절: 입력 수, 매개변수 검사, 감쇠기에 물린 출력이 √(P / 2T_s) ξ_k / b와 같은지 (1e-9),
  CLI 기본값.

## 미룸

- P가 표본 구간 안에서 바뀔 때 원본이 어떤 값을 쓰는지 (지금은 그 시각의 P).
