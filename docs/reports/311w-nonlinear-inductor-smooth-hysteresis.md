# 311w 보고: Nonlinear Inductor·Transformer Smooth 보간, 히스테리시스

- `NonlinearInductor`에 `interpolation=:smooth` (makima)와 `parameterization=:hysteresis` (Jiles-Atherton, 상태 H, M)를
  더했다. 311v 변압기 두 종도 같은 키워드로 쓴다. CLI 키 등록 (Nonlinear Inductor, 두 변압기).
- 기준해 대 Simscape 무부하 기록: flux_current_smooth 1.0e-6, bh_smooth 7.0e-6, hysteresis 3.6e-7,
  hysteresis_minor 3.8e-7, hysteresis_other 5.0e-7.
- Nuri BDF 대 기준해: 1e-8 이하 (5사례).
- 확인한 세부: Smooth 표 밖은 끝 마디 기울기 (마지막 구간 기울기면 3 % 차이). M_s, a 반복 기본 a = 111.7431.
- 단위 시험: 변압기 34개 (Smooth 7, 히스테리시스 8 추가), Nonlinear Inductor 18개.
