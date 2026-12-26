# Simscape 예제의 첨자, 신호, 표본 시각 인계 · 2026-12-27

이 가지는 검증 중인 코드를 보관한다. 통째로 병합하지 않는다. 중단 조건은 [이전 인계 기록](https://github.com/miziyo/nuri/blob/ecaca96ecd4aa37b63d441c88f888a53650f799e/docs/handoff/checkpoint-20261227.md)에 있다. 세션이 초기화되면 다음 시험을 시작하기 전에 진행분을 정리하고 멈춘다.

## 확인한 것

- 기준은 `8057c11b`이다. [부품의 첨자와 연결](../reports/236-component-indices.md), [신호와 표본 시각](../reports/236-sampled-output.md) 변경을 구분해 대조했다. 검사에 사용한 원본 예제와 참조 데이터는 사용자 PC에만 있다.
- 배터리 35개, 유체 139개, 전기 261개에 대해 회로 생성과 TOML 재읽기, 연결한 열 이름과 경고를 검사했다. 변환 80개가 유지되고 1개가 추가됐다. 새 예제의 초기 풀이 실패는 별도다.
- [#507](https://github.com/miziyo/nuri/pull/507)의 환기 면적과 예제 연결 변경은 이 브랜치에 없다. 두 변경을 합친 별도 사본에서 연동 시험을 했다. 최대 걸음이 식인 기존 예제 5개와 신호를 회로 안에서 푸는 예제 4개 중 하나가 겹친다. 여기에 환기와 리튬 전지 예제를 더해 10개를 확인했다. 전부 기존 문서의 비교 열 수와 사건 구간 제외 상대 차이 1e-4 미만을 만족했다. 원시 최대 차이가 1e-4 이상인 사례는 4개다.
- 단독 실행과 회로 내부 신호 처리 옵션을 섞지 않는다. NonlinearInductor는 기존 단독 비교 7열, 신호 경로를 합친 비교 38열이다. 10개 중 리튬 전지의 참조 열은 충돌을 고친 MATLAB 추출기로 따로 만든 자료를 사용했다.

## 다음에 확인할 것

1. AnalogAntiAliasingFilter의 두 번째 변환기에서 15 ms 시점의 전압 차이를 센서 앞단부터 비교한다. 표시값의 오차를 줄이기 위해 문턱이나 반올림 방식을 바꾸지 않는다.
2. StrainGaugeWheatstone의 두 경고와 부품별 입력·전압 단위를 확인한다. 이 변경 전에도 상대 차이가 컸다.
3. 배터리의 특이 회로와 5개 미지원 예제를 우선 점검한다. 부품 언어에서 식 하나를 추가할 때마다 합성식과 435개 변환의 변화를 분리한다.
4. 최대 걸음에 구조체의 필드가 쓰인 태양광 예제 등은 작업 공간 값을 가져오지 못한 경우 경고한다. 값을 임의로 정하지 않는다.

## 시험 방법

`docs/handoff/environment-and-testing.md`의 패키지 경로를 사용한다. 신호 패키지 전체 시험은 `using NuriNetwork`를 먼저 실행한 뒤 `packages/NuriSystem/test/runtests.jl`을 읽는다. 변환기 시험은 `benchmarks/simscape_examples/` 아래의 `test_component_indices.jl`, `test_quantizer.jl`, `test_slew_rate.jl`, `test_repeating_stair.jl`, `test_maximum_step.jl`이다. 추가 제품의 변환 확인과 공식 예제 전체 풀이를 구분한다.
