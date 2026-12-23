# 151 보고서: CAD 만들기 — 회전, 껍질, 되풀이, 거울

## 구현한 것

- `packages/NuriCAD/src/feature_types.jl`, `build_plan.jl`: 작업 `revolve`, `shell`, `pattern`, `mirror`의 키와 검사.
- `packages/NuriCAD/worker/open_cascade_worker.py`: 네 작업의 형상과 면 이름.
- 예제 `examples/cad/pulley.toml` (V 홈 풀리), `examples/cad/housing.toml` (나사 기둥이 있는 상자).
- `benchmarks/bench_cad.jl`: 부품 2개와 풀리 30개를 더했다. `docs/cad.md`에 쓰는 법을 더했다.

조작 (`feature_describe`, `feature_set` 등)은 작업의 표를 읽으므로 고치지 않아도 새 작업을 받는다.

## 테스트 결과

클라우드 (Linux), `NURI_CAD_PYTHON`을 준 상태.

- `packages/NuriCAD/test/runtests.jl`: 124개 통과. 엔진 없이 도는 것이 69개다.
- `packages/NuriOperations/test/model_tests.jl`: 27개 통과.
- `test/cleanup.jl`: 통과.
- `benchmarks/bench_cad.jl`: 11개 통과 (약 60초).
  - 부품 7개의 부피: 손 계산과 상대 차이 6e-16 안.
  - 치수를 바꾼 브래킷 100개, 치수와 구멍 수 (2 ~ 8)를 바꾼 풀리 30개: 이름이 모두 맞는 자리에 있고, 부피 차이는 7e-16 안.

실행하지 않은 것: Windows, 저장소 전체 시험.

### 벤치마크 기준

| 벤치마크 | 종류 | 기준값 | 허용 오차 |
|---|---|---|---|
| 풀리와 상자의 부피 (C1) | 해석해 | 벤치마크 파일에 적은 손 계산 (파푸스 정리) | 상대 1e-9 |
| 풀리 30개의 부피와 구멍의 자리 (C3) | 해석해 | 각도 360 (n − 1) / 구멍 수 | 상대 1e-9, 1e-6 mm |

## 명세와 다른 점

명세 파일은 없다. 설계 문서의 다음 작업 가운데 그림과 화면보다 이것을 먼저 했다. 그림과 화면은 해석 화면의 3D 보기 코드를 같이 쓰므로 그 코드가 들어온 뒤에 한다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 한 바퀴 돌린 풀리의 평평한 면에 이름이 없었다 | 한 바퀴일 때 OpenCASCADE의 이력에 축에 수직인 평면이 빠진다 | 선의 가운데 점이 놓인 면을 찾아 이름을 붙인다 | 해결 |
| 윤곽이 회전축에 닿고 한 바퀴가 아니면 시작 면과 끝 면에 옆면의 이름이 붙었다 (자동 검토가 찾음) | 위의 찾기가 축 위의 선에도 돌았다 | 한 바퀴일 때만 찾고 시험을 더했다 | 해결 |
| `test/cleanup.jl`이 작업 150의 코드에서 실패했다 (다른 스레드가 알려 줌) | `!(x isa T)` 표기는 정리 규칙에 어긋난다 | `!isa(x, T)`로 바꿨다 | 해결 |

## 질문

없음
