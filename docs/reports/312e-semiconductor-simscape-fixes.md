# 312e 보고: 반도체 블록 Simscape 맞추기

- 고친 뒤 Simscape 대비 최대 상대 오차 (DOPRI5/BDF 중 큰 값):
  - Bipolar·JFET·MOSFET (transistors): Q1 8.0e-6, Q2 3.7e-7, Q3 1.3e-6, Q4 4.3e-8, Q5 1.1e-10, Q6 1.3e-10.
  - MOS Capacitor: M2 1.0e-9. SPICE Diode: E3 7.7e-9, E4 6.3e-12.
  - SPICE BJT: N1 5.4e-12, N2 6.4e-12, N3 8.5e-6 (원인 모름, 171 문서와 같음), P1 4.5e-12, P2 1.9e-9.
  - SPICE JFET: J1 1.3e-8, J2 1.2e-11, J3 2.5e-8, P1 1.6e-8, P2 2.8e-8.
  - SPICE MOS: M1 1.4e-6 (벌크 행, 분모 하한 1e-10 A), M2 1.3e-6 (같음), M3 4.3e-9, M4 1.0e-7, P1 1.4e-6, P2 3.2e-8.
  - 광전 소자: O1 8.3e-12, O2 7.1e-6, O3 1.1e-9.
  - Fully Differential Op-Amp 11사례 모두 통과 (전압 6.0e-6 이하, 입력 전류 중앙값 4.9e-5 이하).
- 함께 넣은 전동기 기록 (170 문서)도 해당 벤치마크에서 모두 통과 (브러시 DC, 유도기, 스테퍼, PMSM·BLDC, 스위칭 소자).
- 겪은 문제: 7번은 문서 식이 없어 가설 네 개를 기준해로 풀어 E3 기록에 맞췄다. 9번은 SPICE3 mos3 순서대로 gdsat에
  속도 포화 뒤 전류를 쓰니 M2 4.9e-3 → 1.8e-5 (벌크 행 잡음만 남음).
