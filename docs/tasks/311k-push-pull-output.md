# 311k Push-Pull Output

| Simscape 블록 | Nuri | 포트 | 입력 |
|---|---|---|---|
| Push-Pull Output | `PushPullOutput` (합성 부품) | J | X |

`src/lib_electrical/push_pull_output.jl`. 선형 출력 모델만 있다.

## 식 출처

MathWorks 문서 (pushpulloutput). 식은 V_g = k (X + c) 하나뿐이고 나머지는 글로 설명한다:
제어 전압원 + 직렬 출력 저항 + 병렬 용량 (RC = 전파 지연), 원천 입력은 레일 사이로 제한하고 전원 전압에서 빼서 뒤집는다,
출력과 레일 사이 구분 선형 보호 다이오드 (V_f 0.6 V, R_on 5 Ω).

## 회로 (가정)

- 원천 s: v_s = V₊ + V₋ − clamp(V_g, V₋, V₊) (`PushPullDrive`). V₋ = 0이면 V₊ − V_g.
- s → J 저항 R_out (25 Ω), J → 기준 용량 t_pd/R_out (시작 전압 = Initial output voltage).
- 보호 다이오드 J → V₊ 레일, V₋ 레일 → J. 꺼짐 컨덕턴스 1e-8 S (문서에 매개변수 없음, Simscape 다이오드 기본값).

## 없는 선택지

Quadratic 출력 모델.

## 시험 모델 (`benchmarks/lib_electrical/push_pull_output_fixtures.jl`)

U1: 입력 사인이 두 레일에서 잘림, 1 kΩ 부하. U2: 외부 9 V 사인이 20 Ω을 거쳐 출력을 레일 밖으로 끌어 보호 다이오드가 켜짐.
전파 지연은 25 µs로 둔다 (BDF 최소 걸음 16 eps(max(|t|, 1))가 ns 척도의 첫 걸음을 막음, 식은 시간 척도에 무관).

## 합격 기준

- 기준해 (출력 마디 식, 잘림 시각에서 끊은 DOPRI5 rtol 1e-12) 대비: DOPRI5 1.2e-8, BDF 1.6e-9.
- 케이스 파일 type `push_pull_output`.
