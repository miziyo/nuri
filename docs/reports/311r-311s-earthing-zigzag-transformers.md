# 311r·311s 보고: Earthing Transformer, Zigzag-Delta-Wye Transformer (+ 311q Simscape)

- 311q 3권선 변압기: PC Simscape 기록 W1~W3 (PR #169의 커밋) 대비 DOPRI5 6.1e-8, BDF 2.8e-8. 누설 사슬 꼴 가정이 맞음.
  bench SIMSCAPE_LIMIT 1e-4 → 1e-7.
- 311r Earthing: 문서 자기 회로 식 + PC 측정으로 배치를 정함. 기준해 모델 대 Simscape 단자 어드미턴스 2.1e-13.
  Nuri 대 기준해 DOPRI5 3.6e-8, BDF 6.7e-8.
- 311s Zigzag: 문서에 식이 없어 PC 측정으로 반권선 권수·배치·pu 기준·영상 가지를 정함. 기준해 모델 대 Simscape
  10가지 설정 3e-12. Nuri 대 기준해 DOPRI5 2.2e-8, BDF 3.0e-8.
- 기준해 틀: 자기 회로 → 가지 인덕턴스 행렬, 마디 접속 행렬 A, 내부 마디 KCL 영공간 + L 영공간 제거. 다른 변압기에도 쓸 수 있다.
- 단위 시험 311r 15개, 311s 22개. 작업 폴더 전체 시험 1880 통과, 정리 규칙 시험 11974 통과.
