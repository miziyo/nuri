# 160 후속 보고서 · 화면 배치와 회로 조작

## 구현한 것

- `packages/NuriScreen/web/tool_icons.js`, `app.js`, `style.css`에 도구 그림과 이름을 함께 넣었다. 3D 방향은 입방체에서 해당 면을 채웠다. 잠깐 패널을 접는 집중 보기는 저장한 배치를 바꾸지 않는다.
- `layout.js`, `view3d.js`, `panels/look.js`에서 크기를 직접 적고, 모양을 지우거나 덮어쓰기 전에 취소할 수 있게 했다. 창이 줄면 패널을 줄이되 저장한 크기와 직접 정한 배율은 그대로 둔다.
- `new_analysis.js`, `panels/model.js`에서 형상에 맞는 해석의 용도를 설명한다. 해석을 만드는 중에 다시 눌러도 중복으로 만들지 않고 응답이 끊기면 적던 이름을 유지한다. 다른 파일을 연 뒤 늦게 도착한 응답이 화면을 바꾸지 않게 했다.
- `diagram_view.js`에서 블록을 눌러도 회로가 키보드 초점을 유지한다. 브라우저 시험 네 파일과 [사용법](../screen.md#화면-바꾸기)을 보완했다.

## 테스트 결과

Windows Julia 1.13.3에서 화면 패키지 487개와 바뀐 부분 검사 18,149개가 통과했다. 분리한 사본에서 기존 `test/run_changed.jl`에 기준 파일과 대조한 경로 목록을 주었다. 화면 파일 변경만으로는 이 검사가 화면 패키지를 자동 실행하지 않아 따로 실행했다.

```powershell
julia --startup-file=no packages/NuriScreen/test/runtests.jl
node packages/NuriScreen/test/browser/screen_check.js
node packages/NuriScreen/test/browser/history_check.js
node packages/NuriScreen/test/browser/model_analysis_check.js
node packages/NuriScreen/test/browser/diagram_check.js
$env:NURI_BROWSER = "firefox"
node packages/NuriScreen/test/browser/diagram_check.js
```

- Chromium에서 화면, 작업 이력, 모델에서 해석 만들기, 회로 시험 모두 통과했다. Firefox에서도 회로 시험을 통과했다. 두 브라우저 모두 RC 충전 전압과 이론해의 최대 차이는 5.435e-6 V 이내다. 직류 전동기의 여러 물리량을 확인했다. 휴대폰은 Chromium의 모의 화면에서 가로 넘침과 블록 배치를 확인했다.
- 별도 브라우저 검사에서 Chromium 149와 Firefox 151의 창 너비를 1600, 1024, 800, 761, 390, 1420 px 순서로 바꿨다. 처음 맞춤에서는 형상의 경계 상자 꼭짓점 8개가 모두 보였다. 직접 확대하고 창 크기를 바꾸면 직접 정한 배율이 남았다.
- 전체 저장소 시험, 실물 휴대폰, 사람을 대상으로 한 사용성 시험은 이번 결과에 포함하지 않는다.

## 명세와 다른 점

사용자가 요청한 화면 편의 개선이다. 수치 계산과 파일 형식은 그대로다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 떠 있는 패널이 경계에서 조금씩 이동 | 화면의 소수점 좌표가 저장값과 다름 | 실제 표시 크기로 제한한 뒤 좌표를 정수로 맞춤 | 해결 |
| 회로에서 R을 두 번 눌러도 0도 | Chromium에서 선택할 때 그림이 바뀌며 초점이 본문으로 옮겨감. 변경 전에도 재현 | 주 단추의 기본 동작을 막고 회로에 초점을 둠. 초점과 180도 회전을 함께 검사 | 해결 |
| 동시에 시작한 첫 화면 시험의 시간 초과 | 서버가 제한 시간 안에 시작하지 못함 | 시간을 늘리지 않고 같은 코드로 재실행해 통과 | 우회 |

## 질문

없음
