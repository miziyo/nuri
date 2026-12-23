# 311o 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_electrical/battery_single_particle.jl`: `BatterySingleParticle` (상태 46개, SEI·도금 켜면 49개,
  내부 미지수 I와 Q_H, 모드 = 충전/방전).
- `packages/NuriNetwork/src/lib_electrical/case_registry_311o.jl`: 케이스 파일 type 1개.
- `benchmarks/lib_electrical/battery_single_particle_fixtures.jl`, `bench_battery_single_particle.jl`: S1·S2와 독립 기준해.
- `packages/NuriNetwork/test/lib_electrical/battery_single_particle.jl`: 시작값, 전하 보존, 역함수, 입력 검사, 등록, 기준해.
- 311n Timer 게이트 식 고침 (`timer.jl`, fixture 기준해를 사건 이분법 DOPRI5로 다시 씀, 단위 시험 갱신),
  PC Simscape 기록 `benchmarks/data/simscape_lib_electrical_timer_T1.csv`, `_T2.csv` (PR #147의 커밋).

## 테스트 결과

단위 시험 20개 통과. 기준해 오차 DOPRI5 1.4e-10, BDF 3.7e-7 (S1 온도), 전압만은 4.2e-9 이하. Timer Simscape T1 2.0e-8, T2 1.2e-8 (BDF 3.4e-7). 작업 폴더 전체 시험 1801 통과, 정리 규칙 시험 11637 통과.

## 명세와 다른 점

docs/tasks/311o의 "Nuri와 Simscape의 차이" (기본 OCV 표, 고장·오류 정지 없음, 도금 고갈 규칙 해석).

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 원문을 저장소에 넣을 수 없음 | MathWorks 소스, 공개 저장소 | PC가 자기 말로 사양 정리, 독립 풀이로 검증 | 해결 |
| 기본 OCV 표 없음 | MathWorks 데이터 | Nuri 자체 곡선 | 해결 |
| Timer T2 Simscape 0.87 | 처음 측정 보고의 지연 목표 식이 불완전 | PC가 찾은 게이트 식으로 고침 | 해결 |

## 질문

없음.
