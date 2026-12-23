# 311x 보고: 3상 변압기 포화, H-Bridge, Average-Value VSC (Three-Phase)

- PC Simscape 측정 16사례 (PR #206의 커밋, 이 PR에서 병합).
- 3상 변압기 포화 (선택지): 기준해 대 Simscape S1~S5 3.1e-6 이하, Nuri BDF 대 기준해 4.1e-6 이하. 기존 X1~X4, W1~W3
  비교는 그대로 통과 (부품 이름만 바뀜: 맴돌이 고리 `eddy_limb_a`, 귀환 다리 `eddy_zero_sequence`).
  기자력 미지수 비선형 릴럭턴스는 회로망 Newton이 수렴하지 않아 자속 상태 다리 부품으로 바꿨다.
- H-Bridge (PWM·Averaged Smoothed·역방향·제동): 기준해 대 Simscape 1.0e-7, Nuri DOPRI5·BDF 대 기준해 1.7e-6.
- Average-Value VSC (Three-Phase): 기준해 대 Simscape 2.7e-6, Nuri BDF 대 기준해 2.7e-5 (중성점 누설 기본 1e-5 S).
  Simscape 값 1e-6 S는 회로망 Newton 수렴 문턱 (1e-12 상대) 때문에 쓸 수 없었다.
- 미룸: H-Bridge Unsmoothed (Simscape 표 결함 있음), Average-Value VSC (단상) (지난 주기 평균 = 지연 기억 필요).
- 단위 시험: 포화 10, H-Bridge 26, VSC 11.
