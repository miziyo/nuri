# 206 결과: Driveline 기존 블록 `.ssc` 맞추기 (1차)

## 벤치마크 (기준해 대비 최대 상대 오차, DOPRI5 / BDF)

| 모델 | DOPRI5 | BDF |
|---|---|---|
| S9 스프링 + 감쇠기 | 1.5e-10 | 1.9e-8 |
| S10 스프링 + 쿨롱 마찰 (고착 포함) | 5.2e-11 | 5.8e-9 |
| R2 강체 로프 드럼 | 1.4e-11 | 1.9e-9 |
| R4 충격 흡수기 + 하드 스톱 | 1.5e-10 | 9.3e-9 |
| C2 유니버설 조인트 (입력 A) | 3.6e-11 | 1.7e-9 |

한계는 예전과 같다 (S 1e-6, R·C 파일의 한계). 다른 S, R, C 모델은 바뀌지 않았다.

## 남은 일 (206 2차)

- Tire (Magic Formula) peak 매개변수화·smoothSat, Tire (Simple) 유연성·관성, Vehicle Body 피치,
  비선형 스프링 다항식, Air Spring 표, Torque Converter 용량 계수, Variable Ratio Transmission 기본값.
- 사인 원천: 포트 순서 (B, F)와 속도 원천 부호 F.w − B.w = u를 PC에서 확인.
