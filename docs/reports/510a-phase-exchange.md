# 510a 2상 유체 열교환기 8종

## 구현한 것

[열교환기 구현](../../packages/NuriNetwork/src/lib_fluid_systems/phase_exchange.jl)에서 물리 포트 A1, B1, A2, B2를 연결한다. 두 유로가 받는 열유량을 W 단위로 출력한다. 아래 블록은 각 유로에 압력·에너지 저장을 둔 축약 모델이다.

| 형식 | Julia 생성자 | 대조한 범위 |
|---|---|---|
| 관형 | `CondenserEvaporator2PG`, `CondenserEvaporator2PMA` | 기체 원본·습공기 세분본 5조건에서 1 ms, 101시점 |
| 관형 | `CondenserEvaporatorTL2P` | 열액체와 2상 유체의 정지 전도, 5개 조건의 열유량 101시점 |
| 판형 | `PlateCondenserEvaporatorTL2P` | [판형 보완](510a-phase-plate.md) 후 액체 3조건·증기 1조건 101시점, 혼합물 초기값 |
| 정격 | `SystemLevelHeatExchanger2P2P`, `SystemLevelCondenserEvaporator2PG`, `SystemLevelCondenserEvaporator2PMA`, `SystemLevelCondenserEvaporator2PTL` | 양측 정격 유량과 엔탈피 차에서 각각 구한 열부하 |

- 관형 및 판형은 두 내벽 온도를 대수 미지수로 둔다. 벽 열저항과 양쪽 오염 저항을 직렬로 연결해 T벽₁ − T벽₂ = R Q, Q₁ + Q₂ = 0을 푼다. 전열 면적은 원관 수 × πDL 또는 판 수 × 폭 × 길이 × 확대율이다. 압력 손실과 축열은 등가 관을 사용한다.
- 2상 유체가 정지한 경우 포화 증기 열전도도 k로 kA/D를 계산한다. 양쪽 포트의 동시 흡입·배출은 관통 유량에서 제외한다. 관통 시 512a의 구역별 열전달 식에 내벽 온도를 전달한다. 열교환기 내부는 집중정수 상태이므로 512a의 입구 상태를 별도로 적분하지 않는다.
- 정격 모델은 첫 유로의 ṁ |h입구 − h출구| 또는 지정한 열량에서 UA = Q정격 / |ΔT설계|를 구한다. 부호는 순간 유로 온도 차로 정한다. 정격 유량은 설계 입력이다. 운전 중 실제 유량은 회로 압력과 등가 관에서 결정된다.
- [단위 시험](../../packages/NuriNetwork/test/lib_fluid_systems/phase_exchange.jl), [수치 비교](../../benchmarks/lib_fluid_systems/bench_phase_exchange.jl), [MATLAB 재현](../../benchmarks/matlab/simscape_lib_fluid_systems_phase_exchange.m), [CLI 예제 폴더](../../examples/lib_fluid_systems)에 포함했다.

참고한 공개 설명은 [관형 2P-G의 전열과 전도](https://www.mathworks.com/help/hydro/ref/condenserevaporator2pg.html), [2P-MA](https://www.mathworks.com/help/hydro/ref/condenserevaporator2pma.html), [판형 TL-2P](https://www.mathworks.com/help/hydro/ref/platecondenserevaporatortl2p.html), [정격 2P-G](https://www.mathworks.com/help/hydro/ref/systemlevelcondenserevaporator2pg.html)다. 수치는 이 PC의 R2026a에서 직접 생성했다.

## 테스트 결과

Julia 1.13.3에서 저장소의 로드 경로를 사용했다. 다음 명령의 마지막 줄은 예시 한 건이다.

```powershell
& $julia --startup-file=no -O0 packages/NuriNetwork/test/lib_fluid_systems/phase_exchange.jl
& $julia --startup-file=no -O0 benchmarks/lib_fluid_systems/bench_phase_exchange.jl
& $julia --startup-file=no -O0 bin/nuri.jl run examples/lib_fluid_systems/condenser_evaporator_tl_2p.toml
```

MATLAB에서 `benchmarks/matlab`을 현재 폴더로 설정한다. 첫 호출은 시계열 32개, 둘째 호출은 정격 상태 12개를 만든다.

```matlab
simscape_lib_fluid_systems_phase_exchange()
simscape_lib_fluid_systems_phase_exchange([],[],1:3,true)
```

| 시험 | 결과 |
|---|---|
| 단위 시험 | 273/273. 순·역류와 벽 온도 야코비안의 중앙차분 비교 72건 포함 |
| 조밀·희소 비교 및 열수지 | 592/592. 아래에 별도로 기록한 미인증 과도 오차는 통과 수에 넣지 않았다. |
| 예제 8개 | CLI 종료 코드 모두 0 |
| 정격 열량 60, 100, 120 W | 양쪽 Simscape 내부 유량과 엔탈피에서 각각 계산한 열량 기준 최대 상대 오차 1.67×10⁻⁸ 미만 |
| 정지 전도 | 320, 350, 280, 420 K 및 건도 0.35의 초기 열량 최대 상대 오차 2.5×10⁻¹⁵ 미만 |
| 열액체 관형 5조건·판형 액체 3조건 | 0~1 ms, 101시점. 최대 상대 오차 각각 2.67×10⁻⁹, 2.42×10⁻⁸ 미만 |

### 저장량 수정 전 간격을 줄인 독립 대조

원본 10 µs에서 최대 상대 차이가 0.429%였던 습공기 350 K 회로를 같은 ode14x로 1, 0.5, 0.25 µs 간격에서 재생성하고 동일한 101시점만 비교했다. Simscape 신호끼리의 차이는 10 → 1 µs에서 0.4284%였고 그 뒤 1.184×10⁻¹¹ 및 5.082×10⁻¹¹ 미만이다. 세 신호와 Julia의 상대 차이는 모두 3.331×10⁻⁶ 미만이지만 10⁻⁷은 넘는다. 시간 간격의 영향이 크며 나머지 차이는 미해결이다. 마지막 세 신호 사이의 차이가 단조 감소하지 않아 수렴 차수를 주장하지 않는다.

기체 320 K와 판형 증기 420 K에서 10 → 1 µs 간격 변경에 따른 기준 신호 간 상대 차이는 각각 5.50×10⁻¹², 8.82×10⁻¹³ 미만이다. 이 두 조건의 과도 차이는 같은 방식으로 해소되지 않는다. 원본 CSV와 검사 조건을 유지했다. 별도 실험은 이 PC의 `local/nuri-20261222-155blocks/steps` 아래에 보관했다. 재현하려면 MATLAB 스크립트의 물리형 stride를 각 10, 20, 40으로 놓고 별도 출력 폴더에 4번 2조건을 실행한다.

### 2026-12-22 기체·습공기 저장량 수정

포트의 역류만으로 양 끝 온도를 같은 값으로 놓으면 저장 질량의 변화가 과대해진다. R2026a의 정체 시험에서 초기 온도 대비 입구와 출구 온도 변화의 비는 320 K 기체 조건에서 −0.50129, 습공기 320 K에서 거의 0이었다. 출구 온도 변화에 대한 양 끝 평균의 1차 기울기를 각각 1/4, 1/2로 근사했다. 이 계수는 관측에 근거한 정체 근방의 국소 근사다. 임의의 운전점과 긴 과도 구간에 대한 검증은 남았다.

질량에는 m = pV/(R T평), T평 = T초 + w (T출 − T초)를 쓰고 에너지는 U = m u(T출)로 둔다. 등가 관에서 얻은 순 질량·에너지·수증기 유량을 보존해 압력·온도·습도 변화율을 다시 계산한다. 습공기는 전도항에서 입구 초기 온도와 출구 온도의 열전도도를 평균한다. 전도항의 벽 온도 미분도 함께 고쳤다. 정격형은 변경하지 않았다.

| 시험 | 결과 |
|---|---|
| 단위 | 기존 273개와 보존식 45개 통과 |
| 조밀·희소 벤치마크 | 662개 통과. 기존 592개에 70개를 추가했다. |
| 기체 5조건 | 원본 101시점 최대 상대 오차 6.80×10⁻⁹ 미만 |
| 습공기 5조건 | 0.5, 0.25 µs에서 101시점 최대 상대 오차 1.26×10⁻⁹ 미만 |
| 습공기 원본 | 2·4번은 각각 0.4285%, 3.079×10⁻⁶ 미만으로 여전히 기준 초과. 1·3·5번은 통과 |

원본 시간 간격과 기준 CSV를 유지했다. MATLAB에서 다음 두 식은 별도 세분본을 만든다.

```matlab
simscape_lib_fluid_systems_phase_exchange([],4,1:5,false,20)
simscape_lib_fluid_systems_phase_exchange([],4,1:5,false,40)
```

## 명세와 다른 점

별도 상세 명세 없이 남은 유체 블록 요청에 따라 구현했다. 정격 4종은 열량 설계점까지만 비교했다. Simscape의 다구간 정격 초기화, 유로별 압력 손실 역산 및 유량 변화에 따른 UA 갱신은 미구현이다. 등압 저장조 예제의 동특성을 정격 유량이 흐르는 Simscape 회로와 동등하다고 해석할 수 없다. 물리형은 정지 전도 위주이며 물성표·형상·유동 방향의 전 선택지, 벽 축열 및 복수 구역 이동 검증은 남았다. 공간 수렴 검증 대상인 분포 모델은 없다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 물리형 가변 간격 실행이 60초에 중단됨 | 정지 유량 근처에서 적분이 느려짐 | ode14x로 10 µs 간격, 습공기의 증기·혼합물은 1 µs 간격으로 계산한 뒤 동일한 101시점 대조 | 우회 |
| 일부 열량이 두 배 가까이 계산됨 | 정지 전도와 대류 모델을 구분하지 않음 | 포화 증기 열전도도를 적용하고 동시 흡입을 대류 유량에서 분리 | 해결 |
| 저장량 수정 전 기체와 습공기의 과도 차이 | 유로의 열·압력 응답 차이를 아직 분리하지 못함 | 101시점 오차를 계속 출력한다. 기체 최대 4.61×10⁻⁶, 습공기 최대 0.429%로 10⁻⁷ 초과 | 결정 대기 |
| 판형 증기·혼합물 과도 차이 | 등가 관과 판형 유로의 저장량·분율 차이 가능성 | 최대 상대 차이 각각 2.50×10⁻⁵, 3.93×10⁻⁷ 미만. 초기값만 인증 | 결정 대기 |

## 질문

없음
