# 열전도 막대의 도면 등록

## 구현한 것

`packages/NuriDiagram/src/block_catalog.jl`에서 도면의 고정 목록을 만든 뒤에 `NuriHeat`가 등록한 `heat_rod`도 조회할 수 있게 했다. 기존 목록은 고치지 않고 막대가 들어갈 묶음과 그 안의 블록 목록만 복사한다. 전체 목록과 검색, 단일 블록 조회가 같은 항목을 보여 준다. 열전도 패키지를 아직 불러오지 않았을 때는 만들 수 없는 막대를 노출하지 않는다.

`block_signals.jl`, `block_signal_names.jl`, `block_labels.jl`에 꼭 필요한 입력 8개, 선택 발열률, 세 시간 적분법과 단자 이름을 더했다. `NuriOperations/src/block_keys.jl`은 전용 매개변수 판독기에서도 필수 키를 읽는다. `NuriScreen/web/diagram_symbols.js`는 길이 방향 칸과 열이 이동하는 화살표로 열전도 막대를 나타낸다. 열전도 방정식과 풀이는 바꾸지 않았다.

## 테스트 결과

Windows Julia 1.13.3에서 다음을 각각 새 프로세스로 실행했다. [실행 환경](../handoff/environment-and-testing.md)에 맞추어 패키지 경로를 설정한다. 두 파일을 함께 실행할 때의 예시는 다음과 같다.

```powershell
& $julia --startup-file=no packages/NuriDiagram/test/heat_catalog.jl heat-first
& $julia --startup-file=no packages/NuriDiagram/test/heat_catalog.jl diagram-first
& $julia --startup-file=no -e 'import NuriHeat; include("packages/NuriDiagram/test/runtests.jl")'
& $julia --startup-file=no bin/nuri.jl run examples/system/rod_tank.toml
```

- 열전도부터 불러오는 경우와 도면부터 불러오는 경우 각각 새 시험 묶음 63/63이 통과했다. 도면을 먼저 읽으면 등록 전에는 항목이 없다는 별도 검사도 통과했다. 22개 묶음에 816개 항목이 있고 막대는 1개다. 셀 3, 7, 12개에서 양쪽 온도를 받고 열 유량 2개와 셀마다 하나씩 온도를 보낸다.
- 열전도를 먼저 불러온 직후 도면의 기존 시험 34160/34160이 통과했다. 매개변수가 빠지거나 막대가 중복되지 않는지, 사전에 계산한 목록과 새로 만든 목록의 JSON이 같은지도 확인했다.
- 도면을 먼저 불러온 뒤 실제 명령줄의 `rod_tank`를 끝까지 풀었다. 1000 s에서 탱크 온도는 329.9165689553 K다. 출력의 줄바꿈과 앞뒤 공백을 정규화한 17줄은 기존 정상 실행과 같았다. 원래 로그 SHA-256은 `457a397c2c82fb6e6f92d789fa12b30df41702f1c29409224206e86defd0c1d8`이다.
- 실제 기호 그리기 함수를 Firefox와 Chromium에서 밝고 어두운 배경에 올렸다. 두 크기에서 막대와 다른 다섯 기호를 렌더링했다. 기호 6개가 서로 다르고 선의 중심이 가로 ±24, 세로 ±14 안이었다. 도면 편집의 모든 조작을 브라우저에서 다시 시험한 것은 아니다.

## 명세와 다른 점

열전도 막대를 이미 등록한 상태에서의 도면 시험이 실패해 보완했다. 두 가지 순서의 검사는 패키지 등록이 남지 않도록 따로 실행한다. 같은 시험 환경에서 진행 중인 IGBT 표 방식의 수정 후보도 함께 불러왔다. 이 문서에 딸린 변경에는 그 후보가 없다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 막대가 목록에서 빠지고 목록 재계산 때 길이가 없다는 오류 | 사전 컴파일한 도면 목록과 실행할 때 등록된 블록 수가 다르고 필수 키를 읽지 못했다 | 등록 시점을 확인해 해당 묶음에 막대를 보태고 필요한 입력을 명시했다 | 해결 |
| 처음 만든 시험에서 내용이 같아도 5건 실패 | JSON 객체는 별도로 만든 배열의 내용을 직접 비교하지 않았다 | 기존 시험과 같이 순서를 포함해 직렬화한 전체 JSON을 비교했다 | 해결 |

## 질문

없음
