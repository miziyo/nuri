# 161. 해석 화면 2단계: 결과

명세: `docs/tasks/161-analysis-screen-conditions.md`. 쓰는 법: `docs/screen.md`.

## 구현한 것

- 조작 3개: `material_list`, `case_settings`, `case_history`. 에이전트도 부른다.
- `case_settings`는 키 표에서 자동으로 둘 수 있는 키를 찾는다. 그래서 키 표가 있는 모든 솔버에서 목록이 나온다. 값은 같은 내용으로 끝난 풀이의 판단 기록에서 읽고, 없으면 풀기 전에 아는 규칙으로 구한다 (지금은 `solid3d_static`).
- 케이스 키 `material.name`, `material.yield_strength`.
- 패널 3개: 조건, 자동 설정, 고친 기록. 고친 면과 하중을 3D에 색, 화살표, 이름표로 그린다.

## 재질 표의 출처

| 재질 | 항복 강도 (MPa) | 출처 |
|---|---|---|
| S235, S355 | 235, 355 (두께 40 mm까지) | [EN 1993-1-1 표 3.1](https://cdn.eurocodeapplied.com/design/en1993/steel-design-properties) |
| 스테인리스 1.4301, 1.4404 | 210, 220 (열간 압연 판) | [EN 10088-2](https://roymech.org/Useful_Tables/Matter/Steel_Data/Steel-10088.html), [E와 ν는 EN 1993-1-4](https://www.phd.eng.br/wp-content/uploads/2015/12/en.1993.1.4.2006.pdf) |
| 알루미늄 6061-T6 | 240 (최소) | [최소 항복 강도](https://en.wikipedia.org/wiki/6061), [E, ν, 밀도](https://www.aerospacemetals.com/wp-content/uploads/2023/06/Aluminum-6061-T6-6061-T651.pdf) |
| Ti-6Al-4V 풀림 | 828 (최소) | [ASTM B265](https://www.totalmateria.com/en-us/material/3110111), [E, ν, 밀도](https://www.aerospacemetals.com/wp-content/uploads/2023/07/Titanium-Ti-6Al-4V-Grade-5-Annealed.pdf) |

규격 원문이 아니라 규격을 옮긴 공개 자료에서 확인했다. 1.4404의 밀도 8000은 thyssenkrupp 자료의 값이다. 1.4301의 밀도 7900은 흔히 쓰는 값이고 자료에서 따로 확인하지 못했다.

## 테스트 결과

| 확인 | 결과 |
|---|---|
| `NuriOperations`의 새 시험 | 39개 통과 |
| `NuriOperations`, `NuriScreen`의 나머지 시험 (MCP가 든 main과 합친 뒤) | 모두 통과 |
| 브라우저 시험 `conditions_check.js` | 13가지 통과, 콘솔 오류 0개 |
| 브라우저 시험 `screen_check.js`, `model_check.js` (CAD 화면이 든 main과 합친 뒤) | 모두 통과 |

## 명세와 다른 점

없음.

## 겪은 문제

- 조건을 더한 뒤 고르기를 지우는 사이에 사용자가 다른 면을 고르면 그 고르기가 지워졌다. 그사이 바뀌었으면 그대로 둔다.
- 힘의 x를 고치고 바로 y를 고치면 x가 지워졌다. 새 값을 앞의 고치기가 끝난 뒤의 내용에서 만들게 했다. "지우기"를 두 번 눌러도 하나만 지운다.
- 고치기의 답이나 파일 감시가 늦게 오면, 그사이 누른 다른 파일 대신 앞의 파일이 다시 열렸다. 열려는 파일 (`app.target`)이 아니면 버린다. CAD 모델의 만들기에도 같은 오류가 있어 함께 고쳤다.

## 알려진 한계

- 화면에서 만든 케이스를 풀어서 예제와 같은 응력이 나오는지는 다음 단계의 합격 기준이다. 이번에는 면과 값이 같은 것까지 확인했다.
- 고친 기록에서 되돌린 일은 따로 적히지 않는다.
- 온도에 따른 재질의 변화는 없다.

## 질문

없음.
