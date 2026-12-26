# 대류 식 CUBISTA와 QUICK의 비교표

PR 226의 브랜치에서 `compare_methods("convection", "cubista")`가 낸 표다. 시간은 한 번씩 잰 값이다.

비교: convection 자리, cubista (새 방법)와 quick (기준)

| 문제 | 방법 | 상태 | 격자별 오차 | 차수 | 격자별 시간 (s) | 자료의 크기 (MB) | 그 밖의 값 |
|---|---|---|---|---|---|---|---|
| kovasznay | cubista | 품 | 8: 0.0519, 16: 0.0197, 24: 0.00982 | 1.72 | 0.4, 2.6, 26.6 | 4.2 | reached_steady 0.0 |
| kovasznay | quick | 품 | 8: 0.0642, 16: 0.0193, 24: 0.00884 | 1.93 | 0.425, 2.6, 31.7 | 4.2 | reached_steady 0.0 |
| moving_vortex | cubista | 품 | 16: 0.207, 32: 0.0797, 64: 0.0333 | 1.26 | 0.129, 0.76, 6.99 | 9.57 |  |
| moving_vortex | quick | 품 | 16: 0.109, 32: 0.0704, 64: 0.0277 | 1.34 | 0.109, 0.867, 8.47 | 9.57 |  |
| sine_square | cubista | 품 | 30: 0.0174, 60: 0.00352, 120: 0.000659, 240: 0.000118 | 2.48 | 0.00188, 0.0103, 0.0619, 0.6 | 2.38 | overshoot 0.0, reached_steady 1.0 |
| sine_square | quick | 품 | 30: 0.019, 60: 0.00542, 120: 0.00104, 240: 0.000197 | 2.4 | 0.000758, 0.00387, 0.0216, 0.158 | 2.38 | overshoot 0.00539, reached_steady 1.0 |
| step | cubista | 품 | 30: 0.0449, 60: 0.0263, 120: 0.0152, 240: 0.0088 | 0.791 | 0.00198, 0.0106, 0.0627, 0.542 | 2.38 | overshoot 0.0, reached_steady 1.0 |
| step | quick | 품 | 30: 0.0467, 60: 0.0276, 120: 0.0163, 240: 0.00961 | 0.76 | 0.000734, 0.0039, 0.0269, 0.16 | 2.38 | overshoot 0.0659, reached_steady 1.0 |

같은 정확도를 얻는 시간 (cubista ÷ quick, 1보다 작으면 새 방법이 빠름)
- kovasznay: 1.05
- moving_vortex: 1.5
- sine_square: 1.82
- step: 2.37

새 방법의 자동 검사
- 통과 folder_test: test.jl 통과
- 통과 convergence.kovasznay: 관측 차수 1.72 (1 이상이어야 함)
- 통과 convergence.moving_vortex: 관측 차수 1.26 (1 이상이어야 함)
- 통과 convergence.sine_square: 관측 차수 2.48 (1 이상이어야 함)
- 통과 paper.sine_square.order: 2.479 (논문 2.7 ± 0.3, 논문 5.1절의 관측 차수)
- 통과 paper.step.overshoot: 0.0 (논문 0.0 ± 1.0e-9, 논문 3절의 유계 조건)
