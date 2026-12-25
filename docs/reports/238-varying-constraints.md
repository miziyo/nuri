# 238 보고서: 상태에 따라 바뀌는 제약, 진자, 2상 냉동, 스털링 엔진 예제

명세 파일은 없다. 223, 228, 235, 236, 237에 이은 일이다. 예제마다의 상태는 `docs/simscape-examples.md`에 있다.

## 구현한 것

- **상태에 따라 바뀌는 숨은 제약** (`packages/NuriNetwork/src/varying_constraints.jl`): 캠이 질량을 직접 밀면 v = Y′(θ) ω다.
  계수 Y′가 각도에 따라 바뀐다. 전에는 제약의 계수가 일정한 회로만 풀었다. 이제 제약의 조합 W(x)를 Newton 반복마다 다시 구하고
  dg/dt = W(x)ᵀ (∂F/∂x ẋ + ∂F/∂t) = 0을 푼다. 벗어난 크기는 0.1초의 시간 상수로 되돌린다 (Baumgarte 안정화).
  계수가 일정한 회로는 전과 같은 빠른 방법으로 푼다. `ROADMAP.md`의 개선 목록 ⑦ (캠으로 관성과 종동절 질량을 직접 묶는 것)이 이것으로 풀린다.
- **일정한 입력** (`FixedInputs`, `packages/NuriNetwork/src/fixed_inputs.jl`): 부품에 `input_values = [...]`를 적으면 입력 신호 대신
  그 값 (SI)을 쓴다. 신호가 움직임을 바로 정하는 회로는 신호의 시간 미분이 필요하다. 값이 일정하면 미분이 0이라 풀린다.
- **상태만 있는 비선형 제약식** (`packages/NuriNetwork/src/equation_constraints.jl`): 식 부품의 x² + y² = l² 같은 식을 대수 미지수가
  나올 때까지 미분한다. 직교 좌표의 진자가 풀린다.
- **유량 0에서 시작하는 2상 회로** (`packages/NuriNetwork/src/dependent_states.jl`): 종속 상태의 풀이가 부품의 걸음 한도를 지킨다.
  압력 0에서 값이 없는 식은 지금 값에서 편미분을 구한다. 영공간에 섞인 관계없는 식 (1e-6 크기)을 지운다.
- **겹친 제약의 척도** (`scaled_right_null_space`): 감쇠 1e6과 힘 1이 함께 있으면 정해지지 않는 방향을 잘못 셌다. 행과 열의 크기를 맞춘다.
- **관성이 거의 0인 크랭크** (`packages/NuriNetwork/src/slider_crank.jl`): 내부 미지수를 토크에서 각가속도로 바꾸었다. 전에는 관성
  2.2e-16으로 나누면서 반올림이 커져 걸음이 1e-8 s로 줄었다.
- **예제 옮기기** (`benchmarks/simscape_examples/`): 물성 블록이 없는 2상 유체에 Simscape의 기본 물 표를 쓴다. 마스크가 기본 작업 공간의
  이름을 가리면 마스크의 값을 쓴다 (관 길이 1 m를 0.2 m로 읽던 것). 캠의 종동절 포트 자리와 자체 부품의 출력 단위를 옮긴다.

케이스 파일에는 새 키 `input_values`만 늘었다. 전에 쓰던 케이스 파일은 그대로 읽는다.

## 테스트 결과

- 예제 128개: 맞음 108, 다름 12, 못 풂 8 (전에는 103, 10, 15). 전에 맞던 103개는 모두 그대로 맞는다.
- NuriNetwork (라이브러리 폴더 4개 포함), NuriSystem, NuriDiagram, NuriMultibody의 시험과 정리 규칙을 모두 통과했다.
- `cam_follower_ab_pb.jl` 5는 관성과 질량을 캠으로 바로 이으면 오류를 내는지 보던 시험이다. 이제 풀리므로 에너지 보존을 보는 시험으로 바꾸었다.
- 새 시험: `packages/NuriNetwork/test/varying_constraints.jl` (캠의 힘을 정확한 식과 견줌), `equation_component.jl` 10 (진자),
  `slider_crank.jl` 3b, `dependent_state_scaling.jl` 6과 7. 마지막 시험은 고치기 전의 코드에서 실패한다.

| 새로 풀린 예제 | 가장 큰 차이 | 걸린 시간 |
|---|---|---|
| `Camshaft` | 6.6e-7 | 70 s |
| `InterfacingRotationalAndTranslationalCarOnSlope` | 6.4e-7 | 66 s |
| `PendulumInCartesianAndPolarCoordinates` | 3.3e-6 | 12 s |
| `ActuationCircuitWithCustomPneumaticComponents` | 1.2e-5 | 72 s |
| `TwoPhaseFluidRefrigeration` | 3.3e-5 | 226 s |
| `GammaStirlingEngine` | 6.1e-4 (다름) | 168 s |
| `BoilingWaterin2PDomain` | 0.86 (다름) | 40 s |

## 명세와 다른 점

없음 (명세 파일 없음).

## 읽을 때 주의할 점

- `BoilingWaterin2PDomain`은 온도, 에너지, 뚜껑의 위치가 1.7e-5 안에서 같다. 압력 (0.86)과 속도 (6.8e-3)는 처음 몇 초에만 다르다.
  뚜껑이 물의 압축성 때문에 약 2 kHz로 떨고 401점은 이 떨림을 담지 못한다. Nuri는 상대 허용 오차 1e-4로 풀어 떨림을 지운다.
  1e-5에서는 사건이 10만 번을 넘는다. 떨림이 실제 해라는 것은 추론이다.
- `GammaStirlingEngine`의 정답은 상대 허용 오차 1e-7로 푼 값이다. Nuri를 1e-9와 1e-10으로 풀어도 차이가 6.2e-4와 6.4e-4로 같다.
  그래서 정답 쪽의 오차로 본다. 직접 확인하지는 않았다.
- `PEMFuelCellSystem`은 상대 허용 오차를 1e-8에서 1e-7로 바꾸었다. 시간이 44분에서 29분으로, 차이가 5.9e-3에서 2.2e-4로 줄었다.
  정답은 1e-6으로 푼 값이다. 29분은 아직 느리다.
- `WaterHammerEffect`는 1e-9로 풀게 바꾸었다. 1e-8에서는 짧은 압력 봉우리의 값이 1.3 %까지 다르다. 남은 차이 2.1e-4는 온도의 6e-7 K다.
- `Camshaft`와 `InterfacingRotationalAndTranslationalCarOnSlope`의 시작 속도와 축의 비틀림은 정답의 첫 값을 쓴다. Simscape는 시작 순간의
  식을 풀어 이 값을 정한다. Nuri는 제약에 맞지 않는 시작값을 오류로 알린다.
- 캠의 토크 부호는 견주지 않는다. Nuri는 일률을 보존하는 부호를 쓴다 (문제 기록 057e).
- `ActuationCircuitWithCustomPneumaticComponents`의 실린더 안지름은 자료에 없다. 피스톤 면적에서 D = 2√(A/π)로 정했다. 정답의 벽 온도에서
  거꾸로 구한 넓이 0.0198 m²가 이 값 (0.01985 m²)과 맞는다.
- 상태에 따라 바뀌는 제약의 풀이는 반복마다 영공간을 구한다. 미지수가 수백 개인 회로에서는 느릴 수 있다. 재지 않았다.
- 느린 예제: 연료 전지 29분, 관 속의 증발 279 s, 2상 냉동 226 s, 스털링 엔진 168 s. 첫 번역 시간이 들어 있다.

## 질문

없음.
