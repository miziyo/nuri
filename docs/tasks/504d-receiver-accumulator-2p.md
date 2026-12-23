# 작업 504d: Receiver Accumulator (2P)

작업 폴더 lib_fluid_systems. 블록: SimscapeFluids_lib/Two-Phase Fluid/Tanks & Accumulators/Receiver Accumulator (2P).
원본은 .sscp다. 식은 공개 문서의 뼈대와 PC Simscape 탐침에서 찾았다
([504d 탐침 보고](../reports/504d-receiver-accumulator-2p-probe.md)). 결과는 [504d 보고](../reports/504d-receiver-accumulator-2p.md).

## 파일

- packages/NuriNetwork/src/lib_fluid_systems/receiver_accumulator_2p.jl: `ReceiverAccumulator2P`, `receiver_accumulator_rates`.
- packages/NuriNetwork/test/lib_fluid_systems/receiver_accumulator_2p.jl: 탐침 식 잔차, RA1·RA2 회로, 케이스 파일.
- 케이스 파일 type: receiver_accumulator_2p (case_registry_fluid_systems.jl).

## 포트와 미지수

포트 (AV, AV 에너지, AL, AL 에너지, BV, BV 에너지, BL, BL 에너지, H). Simscape 포트는 LConn [AV AL H], RConn [BV BL L]다.
출력은 액체 부피 분율 L 하나다. 상태 p, M_L, M_V, u_L, u_V. 내부 미지수 ṁ_j, Φ_j (4 포트)와 Q_H.
쓰지 않는 포트는 Cap (2P)으로 막는다.

## 식

식은 ReceiverAccumulator2P docstring과 탐침 보고서의 "식" 절과 같다. 요약:

- 영역 물성: 액체 비체적은 포화 액체로 자르고 (ũ ≤ 0), 증기 비체적은 포화 증기로 자른다 (ũ ≥ 1). 온도는 자르지 않는다.
- 부피 분율 z = M_L v_L/(M_L v_L + M_V v_V), 매끈 함수 λ = 3ξ² − 2ξ³ (폭 z_s).
- 벽 열, 영역 사이 열, 상변화 (분모 h_sV − h_sL, 시간 상수 τ), 포트 유입의 건도 분배, 유출의 액체 몫 w.
- 영역 에너지 식의 여유 질량 1e-4 V/v_sat.
- 압력은 혼합물 하나로 본 밀도 식과 부피 되돌림 항 10 (g − 1) [1/s]의 미분 방정식이다.

## 추정

- 작은 유출에서 Φ − ṁ ht_I (포트 대류의 역류 문턱 몫)를 액체 몫 w로 나눈다. 탐침과 D2 끝에서 8.3 W 다르다
  (PC도 배분 꼴을 찾지 못함). 전체 에너지는 보존된다.

## 미룬 것

- 액체 분율 검사 (V_frac_liq_error), 임계 압력 검사 (p_crit_error) 옵션.
