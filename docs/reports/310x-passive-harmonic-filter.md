# 310x 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_electrical/passive_harmonic_filter.jl`: 조립 블록 `PassiveHarmonicFilterThreePhase`
  (단일 동조, 이중 동조, 2차 고역; 결선 4가지), 소자 값 함수 `passive_harmonic_filter_values`.
- `case_registry_310x.jl`: 케이스 파일 type `passive_harmonic_filter_three_phase`.
- `benchmarks/lib_electrical/passive_harmonic_filter_fixtures.jl`, `bench_passive_harmonic_filter.jl`: S1, D1, H1, N1.
- `packages/NuriNetwork/test/lib_electrical/passive_harmonic_filter.jl`.

## 테스트 결과

단위 시험 27개 통과 (이중 동조 소자 값이 7차, 11차에서 직렬 공진하는지 포함). 기준해 상대 오차: DOPRI5 최대 2.5e-7
(D1 a상 전압), BDF 최대 9.7e-8 (S1). 작업 폴더 전체 1494개, 정리 규칙 10302개 통과.

## 명세와 다른 점

- C형 고역 필터는 없다. 문서 식이 서로 맞지 않는다 (L₂C₂를 기본파에 동조한다고 쓰고, 식은 L₂ = 1/(C₂(2πnf₀)²)이며,
  L과 L₂의 회로 위치가 그림에만 있다).
- 가지 배치는 그림을 못 읽어 Q_f 정의에서 정했다: 단일 동조 R—L—C 직렬, 고역 C—(R∥L), 이중 동조 L—C—(R∥L₂∥C₂).
- 문서의 V (가지 실효 전압)와 정격 선간 전압의 관계가 문서에 없다. Y는 V_LL/√3, 델타는 V_LL, 가지 무효 전력은 Q/3으로
  두었다 (3상 무효 전력이 Q가 되는 선택).
- 복합 3상 포트는 없다 (펼친 a, b, c 포트).

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 기준해가 떠 있는 중성점·델타에서 크게 다름 | 원천 n만 접지이고 원천 L 누설이 0이면 필터 쪽 공통 모드 전압이 정해지지 않음 (색인 2 제약) | 시험 원천에 L 누설 1e-4 S를 둠. 실제 사용에서도 접지 경로가 필요 (인수인계에 적음) | 해결 |
| 기준해 마디 행렬 "singular" | 큰 상태 값에서 차분으로 계수를 뽑아 1e-9 S 항이 반올림에 묻힘 | 계수 행렬은 상태 0에서 만듦 | 해결 |
| 기본 기생 값 (1e-6 Ω)에서 DOPRI5가 10분 넘게 걸림 | 용량 직렬 R·C 시간 상수 ~1e-10 s | 시험은 1e-3 Ω, 1e-6 S로 둠. 기본값으로는 BDF를 쓴다 | 해결 |

## 질문

없음
