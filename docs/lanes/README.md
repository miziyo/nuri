# 라이브러리 작업 폴더 (병렬 진행 규칙)

사용자 결정 (2026-12-17): "그래 그 방법이 맞겠다. 일단 만들고 최적화 하자".
남은 1D 블록 769개를 라이브러리별 작업 폴더 4개로 나눠 클라우드 스레드 4개가 동시에 만든다.
Foundation의 남은 2개 (Multibody Interface)는 이 규칙 밖이다 (PC 스레드가 한다).

**지금 상태 (2026-12-26):** 작업 폴더 4개의 블록은 1개를 빼고 모두 만들었다. 병렬로 만드는 단계는 끝났다. 남은 1개는 `System-Level Refrigeration Cycle (2P)`다.
이제 하는 일은 다른 것 고치기 ([accuracy.md](../accuracy.md) "라. 1D에서 덜 정확한 것")와 빠진 선택지 채우기다. 아래 절차는 1D 블록을 고칠 때도 쓴다.
"코디네이터"와 "스레드"는 이 프로젝트를 나눠 맡은 AI를 뜻한다. AI 하나가 이어서 하면 알리는 단계는 건너뛴다.

## 작업 폴더

| 작업 폴더 | 범위 | 블록 수 | 작업 번호 |
|---|---|---|---|
| `lib_driveline` | Simscape Driveline 전체 | 164 | 200–299 |
| `lib_electrical` | Simscape Electrical 전체, 그 뒤 Simscape Battery | 301 | 300–399 |
| `lib_fluid_valves` | Fluids와 Fluids (Hydraulics)의 밸브, 오리피스, 밸브 작동기, 밸브 힘 (모든 유체 분야) | 132 | 400–499 |
| `lib_fluid_systems` | Fluids와 Fluids (Hydraulics)의 나머지: 관·이음, 작동기, 펌프·모터, 탱크·축압기, 터보 기계, 열교환기, 유체 인터페이스, 저압 블록 | 172 | 500–599 |

블록별 배정은 `docs/lanes/blocks.csv`에 있다. 유체는 분야 (IL, TL, G, MA, 2P, H)가 아니라 부품 종류로 나눴다.
같은 밸브 개구 면적 식을 여러 분야가 함께 쓰기 때문이다.

## 파일 소유

작업 폴더 스레드는 아래 파일만 만들거나 고친다. 그래서 동시에 병합해도 충돌이 거의 없다.

- `packages/NuriNetwork/src/<작업 폴더>/` (주 파일은 `index.jl`. include와 export만 쓴다)
- `packages/NuriNetwork/test/<작업 폴더>/` (`index.jl`에서 시험 파일을 include한다)
- `benchmarks/<작업 폴더>/` (`bench_*.jl`, `*_fixtures.jl`, 기준해 코드)
- `benchmarks/data/`의 새 CSV. 파일 이름은 작업 폴더 이름으로 시작한다 (예: `simscape_lib_driveline_springs_S1.csv`).
- `benchmarks/matlab/`의 새 스크립트. 파일 이름에 작업 폴더 이름을 넣는다 (예: `simscape_lib_driveline_springs.m`).
- `benchmarks/matlab/queue/<작업 폴더>.txt` (PC에서 돌릴 MATLAB 식)
- `docs/tasks|reports|problems/NNN-*.md` (자기 번호 구간만)
- `docs/lanes/<작업 폴더>.md` (자기 진행 기록)
- `docs/simscape-inventory.csv`의 자기 라이브러리 줄 (`benchmark` 열 채우기)
- `examples/<작업 폴더>/` (CLI 케이스 파일)

`docs/progress.md`, `docs/handoff.md`, `README.md`, `ROADMAP.md`는 작업 폴더 스레드가 고치지 않는다. 하루 한 번 모아서 고친다.

### 공통 코드를 고쳐야 할 때

기존 파일 (`packages/*/src/`의 작업 폴더 밖 파일, `NuriSystem`, `NuriODE`, `NuriCore`)을 고치면 다른 작업 폴더에도 영향이 간다.

1. 먼저 작업 폴더 안에서 새 파일로 풀 수 있는지 본다 (새 메서드 추가, 새 타입).
2. 기존 파일을 꼭 고쳐야 하면 그 변경만 따로 작은 PR로 만든다.
3. `test/run_changed.jl`이 그 패키지 전체 시험을 자동으로 고른다. 통과하면 병합한다.
4. 병합 뒤 코디네이터에게 알린다. 코디네이터가 다른 작업 폴더 스레드에 main을 받으라고 전한다.

## 식의 출처 (.ssc)

클라우드에는 MATLAB이 없고 mathworks.com도 막혀 있다. 그래서 PC가 `.ssc` 원본을 한 번 복사해 둔다.

- PC 큐 `benchmarks/matlab/queue/lib_shared.txt`의 `export_ssc_sources()`가 `toolbox/physmod` 아래 `.ssc`를
  사용자 PC의 `julia` 폴더 아래 `local\ssc\`로 복사한다 (`local/`은 커밋하지 않는다).
- 작업 폴더 스레드는 PC 폴더 도구 (device 파일 복사)로 필요한 `.ssc`만 클라우드에 가져와 읽는다.
- PC가 꺼져 있으면 그 작업을 미루고, 이미 받은 `.ssc`가 있는 다른 작업을 먼저 한다.
- 식은 우리 기호로 다시 쓴다. `.ssc` 본문을 저장소에 넣지 않는다.

## 작업 하나의 절차

1. 비슷한 블록을 묶어 작업 하나로 만든다. 같은 식에 매개변수만 다른 블록은 한 작업에 넣는다. 목표는 작업당 5~15개다.
2. `docs/tasks/NNN-*.md`에 식의 출처 (Simscape `.ssc` 또는 문서), 블록, 시험 모델을 쓴다.
3. 구현한다. 코드 규칙은 `AGENTS.md`를 따른다.
4. 기준해를 만든다. 클라우드에서 만든다:
   - 해석해가 있으면 해석해.
   - 없으면 블록 코드와 따로 손으로 세운 식을 `benchmarks/<작업 폴더>/`의 기준해 코드로 쓰고, 엄격한 허용 오차 (rtol 1e-12)로 푼다.
5. 빠른 시험을 돌린다: `julia --project=. test/run_changed.jl`. 바뀐 부분 시험만 돈다 (수 분).
6. Simscape 비교 스크립트를 `benchmarks/matlab/`에 쓰고, 돌릴 식을 `benchmarks/matlab/queue/<작업 폴더>.txt`에 한 줄씩 덧붙인다.
   Simscape CSV가 아직 없으면 그 비교 시험은 CSV가 생길 때까지 건너뛴다 (`isfile` 검사). 건너뛴 것은 보고서에 적는다.
7. 보고서를 쓰고, PR을 만들고, 빠른 시험이 통과하면 병합한다 (사용자 상시 지시: 문제가 없으면 묻지 않고 진행).
8. `docs/lanes/<작업 폴더>.md`에 끝난 블록 수와 Simscape 대기 목록을 적는다.

## 하루 한 번

- **전체 시험:** main에서 `test/runtests.jl`과 `benchmarks/run.jl`을 모두 돈다 (클라우드 약 2시간). 실패하면 원인 작업의 작업 폴더 스레드가 고친다.
- **PC MATLAB 몰아 돌리기:** PC에서 `benchmarks/matlab/run_queue.m`을 한 번 돈다. 모든 작업 폴더의 큐를 차례로 돌고, 끝난 식은 `queue/<작업 폴더>.done.txt`에 적는다.
  새 CSV와 done 파일을 커밋한다. 그 뒤 Simscape 비교 시험이 실제로 돈다. 비교가 실패하면 작업 폴더 스레드가 고친다.
- **진행 기록:** `docs/progress.md`의 블록 완료 수를 `docs/simscape-inventory.csv`로 다시 센다.

## 빠른 시험 (`test/run_changed.jl`)

```
julia --project=. test/run_changed.jl              # origin/main과 비교해 고른 것만 돈다
julia --project=. test/run_changed.jl --plan       # 고른 목록만 본다
```

고르는 규칙은 파일 첫머리 주석에 있다. 작업 폴더 안의 새 파일만 바꾼 작업은 그 작업 폴더 시험, 그 벤치마크, 정리 규칙 검사만 돈다.
기존 공통 파일을 고친 작업은 그 패키지 전체 시험을 돈다.
