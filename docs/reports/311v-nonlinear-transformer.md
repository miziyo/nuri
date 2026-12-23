# 311v 보고: Nonlinear Transformer (2권선·3권선)

- 문서에 회로 연결이 없어 PC가 Simscape 단자 어드미턴스와 무부하 시간 기록을 쟀다 (PR #191의 커밋,
  CSV `simscape_lib_electrical_nonlinear_transformer_{admittance,no_load}.csv`).
- 등가 회로 어드미턴스 대 측정: 결합·분리·3권선 모두 2.5e-15 이하.
- 무부하 기록 대 기준해: linear 2.4e-7, saturation_point 4.6e-6, flux_current 2.1e-5, bh 6.3e-7,
  시작 전류 2.0e-6, 시작 자속 4.0e-7, 3권선 4.6e-6. 차이는 Simscape 기록 시각 (풀이기 점) 보간 수준이다.
- Nuri 대 기준해 (BDF): 9사례 8.6e-8 이하. DOPRI5는 열린 권선의 L·G 시간 상수 (1e-13 s) 때문에 못 쓴다.
- 단위 시험 16개 (구성, 입력 검사, 등록, 기준해 2사례).
- 미룸: Smooth 표, 히스테리시스 (311w, PC 기록은 이미 CSV에 있음).
