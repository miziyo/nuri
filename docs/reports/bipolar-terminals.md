# NPN·PNP 단자와 직류 바이어스 검증

## 구현한 것

- [접합식 변환](../../benchmarks/simscape_examples/bipolar_equation.jl)과 [부품 매개변수](../../benchmarks/simscape_examples/component_blocks.jl)에서 Simscape Electrical의 단자 기준값에 저항의 전압 강하를 반영한다. 측정 전류 I₁에서 에미터 전류를 (h_fe + 1) I₁로 두고 접합 전압은 V₁ − I₁ R_B − (h_fe + 1) I₁ R_E로 계산한다. h 매개변수로 구한 I_S, β_F, V_A를 Nuri의 기존 식 입력으로 넣는다. 수식과 가정은 함수 문서에 있다.
- [회로 변환기](../../benchmarks/simscape_examples/convert.jl)에서 PNP의 R1은 에미터, R2는 컬렉터에 연결한다. 비교 파일의 C.v와 E.v는 외부 단자 순서대로 읽는다. 접합 용량 두 개가 명시적으로 모두 0인 트랜지스터가 있으면 기존 희소 선형 풀이를 선택한다. 피벗 판정의 허용 오차는 바꾸지 않았다.
- [변환 모듈](../../benchmarks/simscape_examples/SimscapeExamples.jl)이 새 함수를 불러온다. [합성 시험](../../benchmarks/simscape_examples/test_bipolar.jl)에서 기준값, 단자 순서, 관측 위치, 잘못된 입력과 직류 해를 검사한다.
- [독립 회로 생성](../../benchmarks/matlab/simscape_bipolar_dc.m)과 [직류 대조](../../benchmarks/simscape_examples/compare_bipolar_dc.jl)로 전류, 전압, 극성, 단자 저항, 측정 온도를 바꿨다.

## 테스트 결과

저장소 루트에서 Nuri 패키지를 경로에 둔다. 첫 시험에는 Simscape가 필요 없다.

```sh
julia --startup-file=no benchmarks/simscape_examples/test_bipolar.jl
```

독립 직류 비교에는 MATLAB과 Simscape Electrical이 필요하다. MATLAB에서 다음 명령으로 새 파일을 만든다.

```matlab
addpath(fullfile(pwd,'benchmarks','matlab'))
simscape_bipolar_dc(fullfile(pwd,'bipolar_dc.csv'))
```

```sh
julia --startup-file=no benchmarks/simscape_examples/compare_bipolar_dc.jl bipolar_dc.csv
```

Windows에서 Julia 1.13.3, MATLAB R2026a를 사용했다. 독립 직류 시험은 96개 중 96개가 풀렸다. 각 행의 계산값과 측정값의 절대 차이를 측정값의 절댓값으로 나눴다. 10⁻⁵ 이내인 컬렉터 전류는 90개, 베이스·에미터 전압은 96개다. 최대 차이는 각각 2.7673×10⁻⁵와 5.164×10⁻⁷다. 비교 스크립트는 각 행의 값을 출력한다. 명령의 종료 코드만으로 합격을 판정할 수 없다.

기존 변환기 시험을 포함한 748개가 통과했다. 그중 새 접합식 시험은 61개다. 추가 제품 435개를 `8958be64`와 양쪽에서 다시 변환해 444개를 검사했다. 양쪽 모두 84개가 변환됐다. 입력 또는 신호 연결이 바뀐 다섯 개와 기존에 맞은 저잡음 증폭기를 다시 풀었다. 시각은 각 401개다.

| 예제 | 이전 | 이번 비교 신호 중 10⁻⁵ 이내 | 최대 정규화 차이 |
|---|---|---|---|
| NPNCharacteristics | 시작 오류 | 10/10 | 1.746×10⁻⁷ |
| PNPCharacteristics | 시작 오류 | 11/11 | 1.745×10⁻⁷ |
| AstableOscillator | 2/20 | 20/20 | 7.729×10⁻⁶ |
| LowNoiseAmplifier | 25/25 | 25/25 | 5.842×10⁻⁷ |
| ColpittsOscillator | 3/20 | 3/20 | 8.174×10⁻⁴ |
| LinearLEDDriver | 시작 오류 | 시작 오류 | 측정 불가 |

저잡음 증폭기에서 연결되지 않은 입력 하나를 0으로 둔 경고가 남는다. 전체 열이 연결됐다는 뜻은 아니다. 첫 435개 실행에 난방, 배터리, 위 여섯 예제의 최신 결과를 대입하면 변환 84개, 계산 완료 71개, 신호 대조 가능 69개, 연결한 모든 신호가 기준 안인 회로 23개, 그중 경고 없는 회로 15개다. 435개 모두를 다시 푼 수치와 구별한다.

## 명세와 다른 점

Simscape 예제 변환에서만 적용한다. 기존 Nuri 트랜지스터 API의 데이터시트 계산법은 바꾸지 않았다. 제시한 식은 단자 측정에 기반한 근사식이다. 모든 온도와 역바이어스 조건에서의 일치를 보장하지 않는다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 전류를 준 회로가 시작하지 못함 | 첫 야코비안에서 접합 기울기가 매우 작아 조밀 경로가 종속 상태로 판정 | 접합 용량이 모두 0인 경우 기존 희소 LU 사용 | 해결 |
| PNP 단자와 비교 이름 불일치 | 물리 포트 순서와 외부 로그의 이름 차이 | 연결과 기록을 각각 시험 | 해결 |
| 모든 트랜지스터에 희소 LU를 적용하면 콜피츠가 중단됨 | 용량이 있는 회로의 종속 상태 처리 | 해당 후보 제외, 용량 회로는 기존 선택 유지 | 해결 |
| 직류 6행의 컬렉터 전류 차이 | h_fe 120, I_c 4 mA, h_oe 200 µS인 측정점에서 차이 재현 | 양쪽 극성과 세 바이어스에서 남는 차이를 기록 | 결정 대기 |
| LED 구동 회로에서 시작 오류 | 광출력과 전기 단자 구분 및 다이오드 모델이 더 필요함 | 다음 변경에서 별도 비교 | 결정 대기 |

## 질문

없음. 다음에는 LED 회로의 광출력과 전원 파형을 함께 검증하고 6행의 h 매개변수 변환을 독립적으로 대조한다.
