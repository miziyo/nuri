# 312g 보고: 나머지 전기 블록 Simscape 맞추기

- 고친 뒤 Simscape 대비 최대 상대 오차 (DOPRI5/BDF 중 큰 값, 한계 1e-5 그대로):
  - Programmable Voltage Source S1·S2·T1·T2 1.4e-9 이하. 스위치 X1~X3, 수동 소자 P3~P5, Supercapacitor S1·S2 2e-10 정도,
    Diffusion Resistor D1 1.2e-11, Constant Current Load (Three-Phase) C1~C3 1e-14 정도.
  - 논리 게이트 L2·L3·L5 3.9e-8, L4 1.2e-9, L7 6e-9, L8 4.6e-9 (L6 포함 모두 통과).
  - 구동기 B2 7.7e-10, Optocoupler B4 5.3e-12. Switch Selector S6 1.0e-11.
  - Gyro S2 7.8e-10. 엔코더 R3 0, 유도 회전자 위치 센서 R4 1.7e-13. Heatsink H5 1.6e-8, H6 4.4e-9, H7 6.4e-10.
  - Solenoid P1 6.1e-9. Machine Mechanical Power M1 3.7e-10. Wind Turbine W1 1.0e-9, I1 3.2e-9.
- 남은 차이 (CSV를 넣지 않음, 한계를 넓히지 않음):
  - Accelerometer S3 9.1e-2: 회로망이 속도의 미분을 주지 않아 "자르고 지연" 식을 정확히 만들 수 없다. 미분 필터 선택지
    (`limit_before_lag=true`)는 기준해 대비 3e-7~4e-8이고 ε와 허용 오차에 따라 경계 사건이 흔들린다 (rtol 1e-11에서
    출력이 한계에 붙는 실패가 있음). 공통 회로망이 across 미분을 주면 고칠 수 있다.
  - Piezo Bender B1 1.0e-3: 외팔보 상수를 1.875로 고친 뒤에도 남는다. 요소가 1개면 맞고 2~4개면 다르다 (점검 스레드).
    질량 비례 감쇠를 집중 질량·대각 질량·배율로 바꾼 가설 6가지는 모두 더 나빴다 (3.7e-3 이상).
  - D Latch S3, S-R Latch S4, D Flip-Flop S1·S2: 다음 묶음.
- 겪은 문제: OR 게이트 감시 함수에서 입력 비율의 위쪽을 자르면 합이 정확히 1에 붙어 사건 위치가 부정확했다 (BDF 2.4e-7).
  위쪽을 자르지 않은 비율 합으로 바꿨다. Gyro "자르고 지연"은 자르기 경계를 방향 없는 감시 함수 모드로 잡아야 DOPRI5가
  1e-9 안에 든다.
