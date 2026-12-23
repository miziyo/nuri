# 312a 보고: Synchronous Machine Model 2.1, GENTPJ

- Nuri 대 기준해 (DOPRI5·BDF): T1 9.3e-11, T2 6.9e-11, J1 1.2e-10, J2 4.0e-10.
- 단위 시험 23 통과 (표준 매개변수 고전 식이 문서 기본값을 재현, 입력 검사, 등록, 기준해).
- 고정자 전류가 단자 전압의 대수식이라 흐름의 야코비안을 `LocalDual`로 구했다 (상 전압 3개와 R·C 속도).
- Simscape 비교는 PC 측정 대기.
