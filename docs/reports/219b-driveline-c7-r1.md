# 219b 보고: Driveline C7 기어 변속기, R1 케이블 Simscape 차이

## 결과

- C7 (Transmission, 기본값): Nuri는 기어와 클러치를 이상 구속으로 둔다. Simscape Transmission에는 늘 켜진
  기어 각 안정화 강성 kp (기본 3e5 N·m/rad)와 감쇠 kv (기본 3e4 N·m·s/rad)가 있다 (PC 확인, 켜고 끄는 선택 없음).
  kp를 1e9로 키운 Simscape 기록과 Nuri는 4e-9 안에서 같다. 기본값 기록과는 3.2e-5 다르다.
  벤치 bench_couplings는 C7을 kp = 1e9 기록 (simscape_lib_driveline_couplings_C7_stiff.csv)과 비교한다.
- R1 (케이블): Simscape 케이블은 질량 모델을 꺼도 케이블 질량의 절반이 몸체 끝에 붙는다 (PC 확인: 케이블 1 kg 기록이
  "케이블 1e-9 kg + 몸체 1.5 kg"과 2.7e-10까지 같다). 저장소의 R1 기록은 이미 케이블 질량 1e-9 kg이라 벤치가 통과한다.
  Nuri 블록은 그대로 둔다. 비교용 기록: simscape_lib_driveline_ropes_springs_R1_lightmass.csv, _R1_defaultmass.csv.

## 기본값 기록 차이의 모양 (C7)

- 고착 직후 출력 속도가 이상 구속보다 약 2e-3 rad/s 높고 시간 상수 약 0.1 s (= kv/kp)로 줄어든다.
  출력 각은 고착마다 약 2.3e-4 rad 앞선다. B 토크 차는 약 1e-2 N·m다.
- 직렬 스프링·감쇠 (미끄럼 중 τ = k_p δ + k_v δ')로 넣어 보면 차이가 2.6e-4로 더 커진다 (고착 때 비틀림이 너무 큼).
  고착 순간 δ = 0으로 두는 꼴은 차이가 거의 없다. 둘 다 맞지 않아 넣지 않았다.

## 질문

- C7 기본값 기록을 맞추려면 Simscape 안정화 항의 정확한 꼴이 필요하다. PC 탐침 (고착 직후 B 토크를 촘촘히 기록,
  kp·kv를 따로 바꿈)으로 찾을 수 있다. 차이가 3.2e-5라 우선순위는 낮다.
