# 152 보고서: CAD 화면

## 구현한 것

- `packages/NuriScreen/web/model.js`: 연 CAD 모델 파일을 읽고, 고치고, 다시 만든다. 에이전트와 같은 조작 (`parameter_set`, `feature_set`, `model_build` 등)만 부른다.
- `web/panels/model.js`: 치수, 작업의 차례, 고른 면에 할 수 있는 일. `web/panels/feature.js`: 작업 하나의 칸.
- `web/layout.js`의 `setAbsent`: 연 파일과 상관없는 패널을 감춘다. 두 패널도 옮기고, 띄우고, 숨기고, 이름을 바꿀 수 있다.
- `FeatureKey`에 값의 꼴 (`kind`)과 고를 수 있는 값 (`choices`)을 더했다. `feature_describe`가 이것을 알려 준다.
- `model_read`에 옆에 있는 STEP의 상태 (`step`)와 파일의 내용 (`data`)을 더했다. `file_list`와 `shape_mesh`가 CAD 모델 파일을 받는다.

## 테스트 결과

클라우드 (Linux), `NURI_CAD_PYTHON`을 준 상태.

- NuriCAD 132개, NuriOperations 1,011개, NuriScreen 402개 통과. `test/cleanup.jl` 통과.
- 브라우저 시험 `test/browser/model_check.js` 13가지, `screen_check.js` 14가지 통과 (Chromium).
  - 새 부품, 치수 고치기, 3D에서 면을 눌러 구멍 뚫기, 두 면 사이 둥글기, 원기둥 더하기의 부피가 손 계산과 상대 1e-9 안.
  - 풀리와 상자 예제의 모든 작업을 칸에서 그대로 "적용"해도 부피가 같다. 칸이 값을 잃지 않는지 보는 시험이다.

실행하지 않은 것: Windows, 실제 휴대폰, Chromium이 아닌 브라우저, 저장소 전체 시험.

## 명세와 다른 점

명세 파일은 없다. 설계 문서의 화면 묶음 가운데 마우스로 그리는 스케치와 구속 조건은 이번에 넣지 않았다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 새 모델을 만들면 3D가 비어 보였다 | 형상이 없을 때의 카메라 (2 m 상자)를 그대로 썼다 | 앞에 형상이 없었으면 새 형상에 맞춘다. 시험을 더했다 | 해결 |
| 만들지 못한 이유가 패널을 내리면 보이지 않았다 | 이유가 패널의 맨 위에 있었다 | 패널을 내려도 위에 붙어 있게 했다 | 해결 |
| `mcp_tests.jl`의 "에이전트 설정 파일"이 `NURI_CAD_PYTHON`을 정한 곳에서 실패했다 (작업 141의 시험) | 시험이 바깥 환경 변수에 기댔다 | 변수가 없는 상태를 시험 안에서 만든다. 확인하는 내용은 같다 | 해결 |

## 질문

없음
