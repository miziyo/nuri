# 311q 보고: Three-Winding Transformer (Three-Phase)

- 311p의 자기 회로 만드는 코드를 권선 목록을 받는 `ee_transformer_parts`로 일반화했다. 2권선 부품 이름과 연결은 그대로다
  (311p 시험 20개 통과).
- `ThreeWindingTransformerThreePhase`는 권선 3개 사슬이다. 중성점 포트는 자기 상 포트 바로 뒤에 온다.
- 기준해 대비 최대 오차: W1 4.3e-8, W2 6.1e-8, W3 4.3e-8 (DOPRI5), BDF 2.9e-8 이하.
- 단위 시험 22개 통과. 작업 폴더 전체 시험 1843 통과, 정리 규칙 시험 11852 통과.
- 남은 것: 누설 가지 꼴 (사슬 가정)을 PC Simscape 기록으로 확인한다.
