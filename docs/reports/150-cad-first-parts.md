# 150 보고서: CAD 만들기 첫 묶음

사용자 결정 (2026-12-23): 형상 엔진은 OpenCASCADE로 시작하고, 나중에 자체 Julia 엔진으로 바꾼다.

## 구현한 것

- `packages/NuriCAD` (새 패키지)
  - `expressions.jl`: 단위가 있는 치수 식.
  - `feature_types.jl`: 작업과 키의 표. 검사와 안내가 같이 쓴다.
  - `model_file.jl`, `build_plan.jl`: 모델 파일을 검사하고, 엔진에 넘길 순서 (mm)로 바꾼다.
  - `shape_engine.jl`: 엔진을 바꿔 끼우는 자리. `open_cascade.jl`, `worker/open_cascade_worker.py`: OpenCASCADE 엔진.
  - `build_model.jl`: STEP을 만들고, Nuri의 STEP 읽기로 다시 읽어 확인한다.
- `packages/NuriOperations/src/model_ops.jl`: 조작 7개 (`feature_describe`, `model_create`, `model_read`, `parameter_set`, `feature_set`, `feature_remove`, `model_build`). 되돌리기와 `revision`은 케이스 파일의 코드를 쓴다. `case_check`와 `case_undo`는 모델 파일도 받는다.
- 예제 `examples/cad/` 5개, `examples/solid3d/bracket_load.toml`, 벤치마크 `benchmarks/bench_cad.jl`, 안내 `docs/cad.md`.

## 테스트 결과

클라우드 (Linux), `NURI_CAD_PYTHON`을 준 상태.

- `packages/NuriCAD/test/runtests.jl`: 76개 통과. 엔진 없이 도는 것이 51개다.
- `packages/NuriOperations/test/runtests.jl`: 360개 통과 (CAD 모델 조작 27개 포함). `NURI_CAD_PYTHON`이 없으면 엔진을 쓰는 시험은 건너뛴다.
- `benchmarks/bench_cad.jl`: 7개 통과 (약 40초).
  - 부품 5개의 부피: 손 계산과 상대 차이 5e-16 안.
  - 치수를 바꾼 브래킷 100개: 부피 차이 7e-16 안, 면 6개의 이름이 모두 맞는 자리에 있다.
- 브래킷 해석: 길이 80 → 100 mm, 두께 8 → 10 mm로 바꾸고 케이스 파일은 그대로 다시 풀었다. 최대 응력 48.3 → 41.8 MPa, 최대 변위 0.0702 → 0.0724 mm. 두 번 모두 자동 요소 나누기가 3 % 안에서 멈췄다.

브래킷 100개의 면 순서는 모두 같았다. 면 번호가 바뀌는 경우 (구멍 수가 바뀔 때)는 시제품에서 확인했다: 첫 구멍이 7번에서 8번으로 바뀌고 이름은 그대로였다.

### 벤치마크 기준

`AGENTS.md`의 규칙에 따라 `docs/benchmarks.md`는 고치지 않고 여기에 적는다.

| 벤치마크 | 종류 | 출처 | 기준값 확인 |
|---|---|---|---|
| 부품 5개 (브래킷, 플랜지, 홈 판 블록, 갈비 판, 둥근 상자)의 부피, 상대 1e-9 (C1) | 해석해 | 벤치마크 파일에 적은 손 계산 | 해석해 |
| 치수를 바꾼 브래킷 100개: 부피 상대 1e-9, 면 6개의 이름과 중심 1e-6 mm (C2) | 해석해 | 치수로 정해지는 면의 자리 | 해석해 |

## 명세와 다른 점

- 명세 파일은 없다. 설계 문서 (<https://claude.ai/artifact/EA7pSujekimE7LYcardXrJ>)를 사용자가 확인하고 시작했다.
- 설계에서는 에이전트 조작이 2번 묶음이었다. 조작 목록 (작업 140)이 먼저 병합되어, 그림을 뺀 조작을 이번에 넣었다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| STEP에서 면 하나의 이름이 빠졌다 | OpenCASCADE의 STEP 쓰기가 위치 변환이 붙은 면의 이름을 빠뜨린다 | 파일에 순서대로 다시 적고, 읽어서 넓이와 중심까지 확인 | 해결 |
| 브래킷 예제의 풀이가 6분이 지나도 끝나지 않았다 | 끈 상태에서는 약 45초라서, 요소를 나눈 뒤의 좌굴 확인이 느린 것으로 보인다 (따로 재지 않음) | 예제에서 `buckling_check = "off"` | 우회. 구조 쪽에서 볼 일 |
| 길이 120, 두께 12 mm, 구멍 3개인 브래킷의 최대 응력이 정해지지 않았다 | 모름 | 구조 해석 스레드에 알림 | 결정 대기 |

## 질문

없음
