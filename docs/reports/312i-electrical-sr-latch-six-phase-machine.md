# 312i 보고: S-R Latch 되먹임, Synchronous Machine (Six-Phase)

- S-R Latch: Simscape S4 0.98 → 2.6e-8 (한계 1e-5 그대로). 기준해 대비 4e-9. 순차 논리 벤치 14/14 통과.
- Synchronous Machine (Six-Phase), 새 블록 (Electrical 238/285):
  - Simscape 대비 S1 8.2e-10, S2 1.2e-7 (S2는 Simscape 1 mH의 병렬 1e-6 S 차이, PC 독립 적분도 1.2e-7).
  - 기준해 (dq pu ODE, 부하를 R_s, L_l에 합침) 대비 S1 8.2e-10, S2 2.7e-9.
- PC 측정 (PR #295 커밋을 이 PR에 넣음): 6상 S1·S2 기록, D Flip-Flop 탐침 40개, S-R Latch 탐침 22개,
  스크립트 benchmarks/matlab/lib_electrical_312i_probe.m, 설명 docs/problems/312i-pc-latch-probe.md.
- 겪은 문제:
  - 6상 기준 전력을 처음에 전체 S로 두어 전류·토크 기준이 2배 틀렸다. PC 측정 (무부하 계자 전류 역산)으로 S/2를 확인했다.
  - 6상 DOPRI5는 0.05 s도 매우 느렸다 (강성). 벤치는 BDF만 쓴다.
- 남은 차이: D Flip-Flop S1·S2 (작업 문서 3절), Passive Harmonic Filter 1e-4, Accelerometer, Piezo Bender.
