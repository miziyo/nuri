# 503k 구형 유압 고정·가변 용량 펌프와 모터 보고서

## 구현한 것

`displacement_h.jl`에 [고정 펌프](https://www.mathworks.com/help/hydro/ref/fixeddisplacementpump.html), [고정 모터](https://www.mathworks.com/help/hydro/ref/fixeddisplacementmotor.html), [가변 펌프](https://www.mathworks.com/help/hydro/ref/variabledisplacementpump.html), [가변 모터](https://www.mathworks.com/help/hydro/ref/variabledisplacementmotor.html)를 구현했다. 포트 순서는 P, T, S다. 공칭 동점도와 밀도로 정한 누설 계수는 운전 동점도와 밀도의 곱에 반비례한다. 같은 체적 효율에서 모터의 누설 계수는 펌프의 값을 효율로 나눈다. 압력 마찰은 압력차와 순간 변위의 절댓값에 비례한다.

## 테스트 결과

`simscape_lib_fluid_systems_displacement_h()`로 이 PC의 MATLAB R2026a에서 각 회로를 실행했다. 고정 펌프와 모터는 각각 27개 회로, 가변 펌프와 모터는 각각 40개 회로를 실행했다. 압력과 속도 부호의 네 조합, 0~0.01 rad/s 저속, 속도와 행정의 반전, 이상 조건, 공칭값 변경, 직렬 저항, 사용자 변위표를 시험했다. 체적 유량·질량 유량·축 토크·압력차와 소산 동력을 검사했다.

| 검사 | 결과 |
|---|---:|
| 야코비안·입력 범위·동력 수지 | 1,710/1,710 |
| 밀집·희소 해법 Simscape 비교 | 2,444/2,444 |
| CLI 예제 | 4/4 |
| 참조 CSV 재생성 | 134개 SHA-256 일치 |

0이 아닌 기준 신호에 대한 최대 상대 오차는 1.11×10⁻¹³ 미만이다. 37번은 두 공급 압력의 차가 10 Pa다. 36번은 이상 조건에서 축과 유압 동력의 합이 10⁻⁸ W 미만이었다. 공칭 속도 188 rad/s와 125 rad/s에서 저속 토크를 대조해 마찰 부호의 전이식을 tanh(80000 ω / ω_nom)로 확인했다.

```sh
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/fixed_displacement_pump_h.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/fixed_displacement_motor_h.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/variable_displacement_pump_h.toml
julia --project=. bin/nuri.jl run examples/lib_fluid_systems/variable_displacement_motor_h.toml
julia --project=. benchmarks/lib_fluid_systems/bench_displacement_h.jl
```

## 명세와 다른 점

해석식 손실과 선형 행정 또는 1차원 변위표 제어를 지원한다. 표 끝에서 선형 외삽한 뒤 변위 상한을 적용한다. 비선형 보간, 효율·손실표와 외부 손실 신호는 시험하지 않았다. TOML의 변위는 m³/rad, 동점도는 m²/s 단위다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 가변 펌프에서 제어 입력 0인데 유량이 남음 | R2026a는 양의 최소 변위를 선택한다 | 선형 모드에서는 행정비 제곱으로 최소·최대 변위 제곱을 보간했다. 표 모드에서는 보간값과 최소 변위의 제곱합 제곱근을 사용하고 최대 용량으로 제한했다 | 해결 |
| 고정 용량과 가변 용량의 기준 회로 수가 다름 | 25~34번과 38~40번은 제어 입력을 요구한다 | 고정 용량에는 1~24번과 35~37번을 사용했다 | 구분 |

## 질문

없음
