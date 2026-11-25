# 016 시제품: 블록 계산 속도

블록 시스템 우변의 동적 호출을 없애는 두 방식을 main과 비교한다. 결과는 문제 기록 `docs/problems/016-block-speed.md`와 명세에 정리한다.

| 파일 | 내용 |
|---|---|
| `typed_rhs.jl` | 방식 A1(튜플 하나), A2(종류별 묶음), 함수 장벽 시험, `Sum` 반복문. 환경 변수 `NURI_VARIANT=main\|tuple\|grouped`, `NURI_BARRIER=1`, `NURI_SUM_LOOP=1` |
| `models.jl` | 측정 모델: C21 연속 접촉·순간 충돌(DOPRI5), TwoMasses, 건물 10·100방, 열 격자 100·10,000 절점(BDF) |
| `measure.jl` | 한 모델을 한 방식으로 잰다 (새 프로세스마다): 첫 실행 시간, 예비 실행 뒤 시간, 우변 한 번의 시간·할당. 출력을 이진 파일로 써서 main과 비교한다 |
| `run_all.sh` | 모든 모델 × 세 방식 |
| `setup_cost.jl`, `small_model_cost.jl`, `small_rhs_parts.jl` | 작은 모델에서 준비 비용과 호출 비용을 나눠 잰다 |
| `debug_alloc.jl` | A2의 할당 원인 찾기 (문제 기록 1.2) |
| `results/sweep1.csv` | 첫 전체 측정 (A2는 `Sum` 수정 전) |
| `results/events_system_grouped.csv` | A2 + `Sum` 반복문으로 `events_system_work_precision.jl` 한 회차 |

실행 예 (저장소 최상위에서):

```
NURI_VARIANT=grouped NURI_SUM_LOOP=1 julia --project=. prototypes/016-block-speed/measure.jl contact prototypes/016-block-speed/results
NURI_VARIANT=grouped NURI_SUM_LOOP=1 julia --project=. -L prototypes/016-block-speed/typed_rhs.jl benchmarks/compare/events_system_work_precision.jl 결과.csv
```
