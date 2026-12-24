# 220 보고서: 한 스케치에 떨어진 윤곽 여러 개

한 스케치에 서로 떨어진 닫힌 윤곽을 여럿 그리고, 한 번에 밀거나 돌릴 수 있게 했다. 전에는 `many_outlines` 오류가 났다.

## 구현한 것

- **윤곽 읽기** (`sketch_loops`): 떨어진 윤곽마다 바깥 윤곽과 구멍의 목록을 만든다. 구멍 안의 윤곽은 다시 살이다.
- **형상 엔진** (`profile_face`): 윤곽마다 면을 만들어 모은다. 돌출 (더하기, 파내기, 만나는 데까지, 띄우기)과 회전에 쓴다. 겹치거나 닿은 윤곽은 `bad_profile` 오류다.
- `loft`, `sweep`, `twist`는 윤곽이 여럿이면 `many_outlines` 오류를 낸다.
- **화면**: 스케치의 상태에 윤곽의 수가 보인다 ("닫힌 윤곽 3개, 구멍 1개").

## 테스트 결과

| 비교 | 결과 |
|---|---|
| 윤곽 셋 (하나에 구멍)의 돌출, 파내기, 1 mm 띄우기, 지붕까지 밀기와 손 계산 | 1e-9 안 |
| 같은 윤곽의 회전 (360도, 90도)과 파푸스 식 | 1e-6 안 |
| build123d 예제 31 (윤곽 5개를 한 스케치로) | 부피 차이 0.0000% |

- 통과: NuriCAD, NuriOperations, NuriScreen, 정리 규칙의 시험, CAD 벤치마크 4개, 브라우저 시험 `sketch_check.js` (떨어진 윤곽 그리기를 더함), `tool_tutorial_check.js`, `model_check.js`, `history_check.js`, `tutorial_check.js`, `assembly_check.js`.
- 시험하지 않은 것: Windows, Firefox.

## 느리거나 덜 정확한 것

- 새로 생긴 것은 없다.

## 명세와 다른 점

- 명세 문서는 없다. 순서는 `docs/cad-tutorials.md`의 "빠진 기능"을 따랐다.
- 그 표는 이 기능이 필요한 튜토리얼로 `ex33_growing_squares`를 적었다. 이 튜토리얼은 사각형마다 미는 길이가 달라서 한 번에 밀 수 없다. 그래서 `ex31_nested_patterns`를 다시 만들었다.

## 겪은 문제

없다.

## 질문

없다.
