# 311l 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_electrical/switch_selector.jl`: `SemiconductorSwitchSelector` (고른 기존 부품을 돌려주는
  생성 함수).
- `packages/NuriNetwork/src/lib_electrical/case_registry_311l.jl`: 케이스 파일 type 1개 (이상 소자 키).
- `benchmarks/lib_electrical/switch_selector_fixtures.jl`, `bench_switch_selector.jl`: 시험 모델 S1~S6과 기준해.
- `packages/NuriNetwork/test/lib_electrical/switch_selector.jl`: 선택, 입력 검사, 등록, 기준해 (BDF).

## 테스트 결과

단위 시험 19개 통과. 기준해 상대 오차: S1~S5 최대 2.0e-16, S6 0 (같은 부품). 작업 폴더 전체 시험 1739 통과, 정리 규칙 시험 11402 통과.

## 명세와 다른 점

- N-Channel IGBT, Thyristor (높은 충실도)는 Nuri에 블록이 없어 고를 수 없다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| S6를 직류 원천으로 t = 0에 걸면 BDF 첫 걸음 실패, 게이트를 직류 원천에 바로 이으면 특이 행렬 | MOSFET 단자 용량의 ns 과도, 원천-용량 고리 | 304d Q5처럼 0에서 시작하는 사인 원천과 게이트 저항 10 Ω | 해결 |

## 질문

없음.
