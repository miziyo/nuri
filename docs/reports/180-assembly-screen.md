# 180 보고서: 조립품 화면

작업 159에서 만든 조립품을 화면에서 만들고 고친다. 사용자가 승인한 계획의 2단계다. 쓰는 법은 `docs/screen.md`의 "조립품 만들기"에 있다.

## 구현한 것

- "새 조립품" 단추, 조립품 파일의 목록과 열기.
- "조립품" 패널: 부품 더하기, 고정, 숨기기, 지우기, 맞춤 고치기, 끄기, 지우기, 겹친 부품, 되돌리기.
- 두 면을 차례로 누르면 3D 위의 막대가 그 면에 맞는 맞춤만 보인다.
- 새 부품은 앞의 부품 옆에 놓인다. 겹쳐 놓이면 맞출 면을 누를 수 없기 때문이다.
- `web/model.js`에서 파일을 읽고, 고치고, 다시 만드는 부분을 `web/built_file.js`로 옮겼다. CAD 모델과 조립품이 함께 쓴다.
- `shape_mesh`, `shape_image`, `file_list`가 조립품 파일을 안다.

## 테스트 결과

클라우드 (Linux), OpenCASCADE 7.9.3.

- `test/browser/assembly_check.js` (Chromium): 마우스로 면을 눌러 판 두 장과 볼트를 조립했다. 자리는 손 계산과 1e-6 mm 안이다. 볼트 머리가 1 mm 파고든 부피는 손 계산과 상대 오차 1e-6 안이다.
- Firefox (Selenium): 같은 조립, 맞춤 끄기, Ctrl+Z, 부품 숨기기 통과. 화면의 오류는 없었다.
- 다른 브라우저 시험 10개 통과: history, model, sketch, tutorial, screen, features, conditions, results, model_analysis, inner_space. 이 작업에서는 diagram, heat, flow, vibration을 돌리지 않았다.
- NuriScreen과 NuriOperations의 시험, `test/cleanup.jl` 통과.

## 명세와 다른 점

없음.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 맞춘 바로 뒤에 누른 면이 골라지지 않는다 | STEP을 다 만든 뒤에 고르기를 지워서, 그동안 누른 면도 지워졌다 | 조작을 부르기 전에 지운다 | 해결 |
| 관을 고친 뒤 속 공간 모델을 열어도 새로 만들지 않는다 (`inner_space_check.js` 실패) | 코드를 `built_file.js`로 옮길 때 그사이 main에 들어온 네 줄을 빠뜨렸다 | 네 줄을 되살리고, main의 `model.js`와 줄마다 비교했다 | 해결 |

## 질문

없음.

## 남은 일

- 3단계: 맞닿은 면을 찾아 접촉 해석 만들기.
- Windows에서는 해 보지 않았다.
- 고칠 때마다 STEP을 다시 만들어서 약 1.2초 걸린다 (부품 6개, 클라우드).
