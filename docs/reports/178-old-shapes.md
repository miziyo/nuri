# 178. 오래된 형상 알리기

쓰는 법: `docs/screen.md` "관의 속 공간 뽑기".

## 목표와 합격 기준

- CAD 모델을 고친 뒤 STEP을 다시 만들지 않은 채 풀면, 고치기 전의 형상을 푼다. 풀기 전에 이것을 알린다.
- 화면의 단추 하나로 새 형상을 만든다. 에이전트도 같은 경고와 부를 조작을 받는다.

## 구현한 것

- `packages/NuriOperations/src/old_shapes.jl`: 케이스의 STEP 옆에 있는 모델과, 그 모델이 가져온 STEP의 모델을 거슬러 올라간다. 다시 만들 모델을 만들 차례대로 준다.
- `case_check`와 `run_start`: 경고 `old_shape`. `case_check`의 `old_shapes`가 부를 조작의 목록이다. 풀이를 막지는 않는다.
- 화면: "조건"과 "결과" 패널에 알림과 "형상 다시 만들기"가 나온다. 케이스를 연 동안 모델이 바뀌어도 바로 알린다.

## 결과

- 관의 안지름을 12 mm에서 14 mm로 바꾸면 `pipe.toml`, `pipe-fluid.toml`을 차례로 알린다. 다시 만든 속 공간의 넓이는 식과 1e-3 안에서 같다.

## 한계

- 고친 시각만 본다. 복사하거나 내려받은 폴더에서는 같은 형상도 오래된 것으로 나올 수 있다. 그래서 풀이를 막지 않는다.

## 시험

- `packages/NuriOperations/test/old_shape_tests.jl`
- `packages/NuriScreen/test/browser/inner_space_check.js`
