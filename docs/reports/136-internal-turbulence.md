# 136 보고서: 내부 유동의 난류 (Realizable k-ε + 벽 법칙)

명세: `docs/tasks/136-internal-turbulence.md`.

## OpenFOAM 설치본 문제

conda-forge의 OpenFOAM 2412는 점성 힘을 틀리게 센다. 이 작업의 첫 기준값도 그래서 틀렸다.

| 확인 | icoFoam (conda 2412) | simpleFoam, pisoFoam (conda 2412) | simpleFoam (Ubuntu 1912) |
|---|---|---|---|
| 층류 관, Re 100, 같은 격자: 압력 기울기 / 이론 | 1.004 | 1.252 | 1.004 |

- interFoam (conda 2412)도 틀린다. 정확도 점검 스레드가 두 벽 사이의 층류 감쇠에서 점성이 약 34% 큰 것을 확인했다.
- 같은 스레드가 Ubuntu 1912로 다시 푼 값: 구 Re 100의 항력 1.1023 → 1.1003, 물기둥 붕괴 (N=16) 0.3% 차이. 앞 작업의 판정은 그대로다.
- 난류 풀이의 기준은 Ubuntu 24.04의 `openfoam` 1912 (apt)로 만든다. 이 설치본은 `controlDict`에 `functions`가 있으면 멈춘다.

