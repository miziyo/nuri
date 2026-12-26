# 311o 후속 보고서 · 단일 입자 전지 예제 2개

## 구현한 것

- `benchmarks/simscape_examples/battery_blocks.jl`에서 전극마다 다른 확산계수, 활물질 체적분율, 격자 수, 초기 조건과 전위 표를 기존 `BatterySingleParticle`에 연결한다. 전위 표의 축은 절대 농도 비와 정규화한 농도 비를 구별한다.
- `SimscapeExamples.jl`과 `convert.jl`은 해당 블록의 정확한 라이브러리 이름에만 새 변환기를 적용한다. 수치 솔버, 기본 물성, 비교 기준은 그대로다.
- `test_battery_examples.jl`은 합성 입력으로 포트 차례와 단위 환산, TOML을 거친 초기 상태, 전위 보간과 미지원 입력을 확인한다.
- `check_particle_states.jl`은 일반 풀이와 상태를 기록한 풀이의 출력이 같은지 먼저 검사한다. 상태에서 농도와 충전 상태를 계산해 기준 열의 이름과 단위로 대조한다. 기준값으로 빈 출력을 채우지 않는다.

## 테스트 결과

Windows Julia 1.13.3에서 `--startup-file=no`로 확인했다. 변경 전 코드는 `4d30b405`다. 이후 `76b1cdad`까지 예제 변환기와 1D 패키지에는 변경이 없다.

| 항목 | 결과 |
|---|---:|
| 기존 단위 시험 `battery_single_particle.jl` | 20/20 |
| 기존 `bench_battery_single_particle.jl` S1·S2 | 10/10 |
| 합성 변환 시험 | 43/43 |
| 확산계수 예제와 활물질 체적분율 예제 | 각 141/141 |
| 변경 경로 5개에 대한 `test/run_changed.jl`의 정리 규칙 | 18,168/18,168 |

예제 모음의 두 하위 폴더와 기준 자료가 있는 PC에서 저장소 루트를 기준으로 실행한다.

```text
julia --startup-file=no --project=. benchmarks/simscape_examples/test_battery_examples.jl
julia --startup-file=no --project=. benchmarks/simscape_examples/check_particle_states.jl <Battery 예제 모음 폴더>
julia --startup-file=no --project=. benchmarks/lib_electrical/bench_battery_single_particle.jl
```

예제마다 401개 시각, 212열 가운데 아래 116열을 비교했다. 기존 `column_scales`가 정한 크기로 나눈 최대 절대차가 모든 열에서 1e-4 미만이다. 기록 시각 차이는 10 ns 이내다. 시각을 옮기거나 사건 근처의 점을 빼지 않았다.

| 예제 | 전압·온도·시계 4열 | 상태와 파생값 112열 | 그중 충전 상태 |
|---|---:|---:|---:|
| BatterySingleParticleDiffusion | 1.88521e-7 | 8.14428e-6 | 1.67174e-11 |
| BatterySingleParticleVolumeFraction | 3.09062e-7 | 2.59244e-6 | 1.21423e-12 |

추가 열에서 가장 큰 차이는 둘 다 양극 쪽 전해질 농도다. 전극별 껍질의 농도와 농도 비 등 같은 상태에서 나온 값도 따로 센다. 두 번째 풀이로 전지 상태를 읽고 표준 출력과 사건 기록을 대조했다. 두 예제 모두 96열은 비교하지 않았다.

추가 제품 435개에서 변경 전후 변환을 비교했다. 케이스로 쓴 수는 78개에서 80개가 됐다. 나머지 433개는 변환 성공 시 정렬한 TOML의 해시와 신호 연결·경고를, 실패 시 단계와 사유 분류를 대조했다. 441개 검사가 통과했다. 기존 5개 모델에서 양쪽 모두 스택 넘침 경고가 나왔다. 이 점검은 435개 전체의 풀이 성공을 뜻하지 않는다.

## 명세와 다른 점

기존 [311o 명세](../tasks/311o-battery-single-particle.md)의 부품을 공식 예제에 연결한 후속 작업이다. 부품 벤치마크의 기준 1e-6과 공식 예제의 기준 1e-4를 각각 적용했다. 격자와 적분기는 바꾸지 않았다. 이 보고서에는 전체 저장소의 회귀 시험 결과를 포함하지 않았다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 전지 블록을 예제 전용 부품으로 처리 | 라이브러리 이름을 모름 | 해당 항목에만 변환 함수 등록 | 해결 |
| 그래프용 탐침 경고 각 8건 | `SimscapeProbe`를 직접 옮기지 못함 | 전지 상태에서 별도로 계산한 열만 명시. 다른 경고는 시험에서 검출 | 받아들임 |
| 블록 목록 검사가 `heat_rod`에서 실패 | 정리 시험이 먼저 열 패키지를 불러 블록 등록 목록을 바꿈 | 별도 프로세스에서 원래 순서로 목록과 그림 시험 34,031개 통과. 정리 시험은 마지막에 실행 | 해결 |

## 질문

없음. 도금과 내부 피막 성장을 켠 전지, 선형 외삽, 서로 다른 Bruggeman 지수, 지원하지 않는 초기 조건은 이유를 알리고 거부한다.
