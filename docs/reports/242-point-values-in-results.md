# 242 보고서: 결과에 정한 점의 값

케이스의 `[[point]]`에 적은 점의 변위와 응력을 결과의 표에 적는다. 전에는 풀이의 글 (`summary`)에만 나와서, 화면과 조작 `result_read`로는 읽을 수 없었다.

## 구현한 것

- 구조 해석 (`solid3d_static`)과 접촉 해석 (`solid3d_contact`)의 결과에 점마다 다음 값을 적는다.

| 이름 | 값 |
|---|---|
| `<점>_point_displacement` | 변위의 세 성분 (m) |
| `<점>_point_von_mises` | von Mises 응력 (Pa) |
| `<점>_point_stress` | 응력의 성분 xx, yy, zz, yz, xz, xy (Pa) |
| `<점>_point_plastic_strain` | 영구 변형률. 영구 변형을 풀 때만 나온다 |

- 이름에 `_point_`를 넣었다. 점의 이름이 `inner_max`여도 부품 `inner`의 최댓값과 섞이지 않는다.
- 화면의 결과 표에도 나온다.

## 비교

- 고르게 당긴 막대: 응력과 변위가 이론 값과 같다 (상대 차이 1e-5와 1e-4 안).
- 항복한 고리: 점의 값이 3D에서 같은 자리를 누른 값 (`result_probe`)과 같다 (응력과 변위 2% 안). 차이는 3D 값이 격자 사이를 잇기 때문에 생긴다.

## 한계

- 화면에서 점을 더하거나 지우지 못한다. 케이스 파일이나 조작 `case_edit`로 적는다. 화면에서 누른 점은 다시 풀어도 남는다.

## 테스트 결과

| 명령 | 결과 |
|---|---|
| `packages/NuriOperations/test`의 시험 파일 모두 (두 부분으로 나눔) | 통과 |
| `packages/NuriScreen/test/runtests.jl` | 통과 |
| `contact_yielding_check.js` (Chromium) | 통과 |
| `test/cleanup.jl` | 통과 |

## 명세와 다른 점

명세가 없는 작업이다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 점의 이름이 `inner_max`면 판정이 부품의 값으로 읽을 수 있음 | 판정이 이름의 끝 (`_max_von_mises`)으로 부품을 찾음 | 점의 값 이름에 `_point_`를 넣음 | 해결 |

## 질문

없음
