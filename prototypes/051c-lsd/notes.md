# 051c Limited-Slip Differential 준비 (중단)

2026-12-13 사용자 결정: "simscape 안의 블록 아무 것도 추가 패키지 없는 상태에서의 기본적 블록을 구현해서 시운전".
Driveline은 추가 패키지라서 이 작업을 멈춘다. 다시 할 때 이 폴더에서 시작한다.

- models.jl: 시험 모델 LS1~LS4 (051 differential_parts + S1·S2 사이 클러치, 속도 표 마찰).
- reference.jl: 독립 기준해 (051 reference.jl의 Newton 우변 + 붙음·미끄럼 사건 이분법).
- 상태: LS1이 t = 1.769 s 미끄럼 0 사건 뒤 DormandPrince 걸음 너무 작음으로 멈춘다.
  그 점에서 따로 계산한 잠김 토크는 −1.30 N·m (한계 3.5 안)이라 잠김이 맞다. 사건 고리의 모드 결정 경로에 결함이 있다 (아직 못 찾음).
- Simscape 비교 모델, Nuri 시제품, 명세는 아직 없다.
