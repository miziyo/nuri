# 046 작업 중 겪은 문제와 해결

작업 046 (합성 부품, Synchronizer, Double-Sided Synchronizer)의 준비, 구현, 검수에서 겪은 문제를 기록한다. 준비 기록은 `prototypes/046-synchronizer/notes.md`에 있다. 손 조립에서 찾은 회로망 결함은 044, 045 문제 기록에 있다.

상태의 뜻: **해결**(다시 생기지 않게 고침), **받아들임**(이유를 적고 그대로 둠), **우회**(원인은 남았지만 다른 방법으로 피함), **결정 대기**(사용자가 정해야 함).

## 요약 표

| 번호 | 단계 | 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|---|---|
| 0.1 | 준비 | Double-Sided 손 조립의 부품 순서 (dog A, dog B, cone A, cone B)가 합성 부품 순서와 달랐다 | 처음 손 조립을 Simscape 연결 순서대로 썼다 | 손 조립, 기준해, 측정 스크립트를 합성 부품 순서 (dog A, cone A, dog B, cone B, detent)로 바꾸고 기준해를 그 순서로 만들었다 (출력 7행 X1, 8행 X2) | 해결 |
| 0.2 | 준비 | backlash·dynamicmodal dog에 처음 잠김 표시를 어떻게 줄지 몰랐다 | Simscape는 모든 dog 모델에 `initial_state_engaged`를 넘기지만 Nuri의 두 부품에는 그 키워드가 없다 | Simscape 시험: SI1 (backlash locked)은 표시 없이 1.5e-8, SI3 (dynamicmodal locked) = SI4 (coneLocked). 표시를 주지 않는다 | 해결 |
| 0.3 | 준비 | Double-Sided의 잠긴 처음 상태가 Simscape에서 컴파일되지 않았다 (DI1~DI4, DZ1~DZ5) | dog A, B가 같은 X0를 반대 방향으로 써서 dir X0 ≥ 0이 X0 = 0만 허용하고, 잠긴 cone은 |X0| ≥ gap이어야 한다 | dog X0 0, cone X0 ∓3.5 mm로 네 상태 (DY1, DY2, DY4, DY5)가 풀리고 손 조립과 4.3e-9 안에서 맞는다. Nuri 하위 부품 검사가 같은 경우를 거부한다 | 해결 |
| 0.4 | 준비 | SI2 (dynamicmodal, dog X0 = gap + h = 15 mm)가 Simscape와 0.16 다르다 | Modal Dog Clutch 링이 앞 멈춤 경계에서 정확히 시작하는 경우다. Simscape 링은 처음 1 ms에 0.1 m/s (= v_tol)로 움직인다. 040의 정지 접촉 떠남 규칙과 처음 모드의 차이로 보인다 | 14 mm로 떼면 6.5e-10. 048에서 해결: 링을 앞 접촉에서 시작 (SI2 5.7e-10, 벤치마크에 더함, `docs/problems/048-modal-front-start.md`) | 해결 (048) |
| 0.5 | 준비 | SY3의 사건 수가 방법마다 다르다 (DOPRI5 29, BDF 39, NDF 44) | 2.0068 s 뒤 cone 링이 뒤 멈춤 경계에 힘 없이 쉬고, BDF·NDF의 위치 오차가 045 띠 ε보다 커서 떠남·닿음 사건 쌍을 낸다 (045 문제 2.3) | 결과는 같다 (BDF 기준해 오차 2.3e-10). B3은 SY3, SY4, SY6의 DOPRI5 사건 수만 본다 | 받아들임 |
| 0.6 | 준비 | DS1 DOPRI5 rtol 1e-6만 기준해 오차 2.6e-3 | cone A 링이 detent 마찰 띠 안에서 멈추는 위치가 경로에 민감하다 (약 9 µm) | rtol 1e-8이면 2.6e-7. B1 한계는 측정의 3배 | 받아들임 |
| 0.7 | 준비 (속도) | 시험 속도 판정 불합격: DS2 ndf/ode15s 한 점 1.28 (나머지 최대 0.89) | backlash 모델 (SY2, DS2)에서 BDF·NDF 오차가 rtol 1e-11 아래로 느리게 준다 (rtol 1e-12에서 약 5e-9). 기준해는 rtol 1e-14와 2.7e-11 차이라 충분히 정확하다. 단독 backlash 모델 (BK1~BK3)과 clutch 모델 (SY1, DS1)은 정상이다. 조사 결과 가장 유력한 원인은 BDF 사건의 시각과 상태가 마지막 걸음의 보간값에서 나오고 그 오차를 rtol로 제어하지 않는 것이다 (사건 시각 오차 BDF rtol 1e-12 5e-11 s, DOPRI5 3e-14 s, 스냅 속도 3 m/s). Newton 판정, 대수 해 허용치, 가중치, 모드 선택은 기각했다 | 합성 부품과 상관없는 NuriODE BDF 결함이다. 사용자 결정 (2026-12-03): 046을 먼저 병합하고, 047에서 BDF를 고친 뒤 번갈아 측정한다. 047 (차이 형태, 기록 저장·복원) 뒤 3회차 합격: 최대 0.45 (DS3 ndf), DS2 ndf 0.35. 047 문제 기록 0.3, 0.4 | 해결 (047) |
| 1.1 | 구현 | 구현 에이전트가 테스트를 실행하지 못했다 | kiro 세션은 파일 도구만 쓴다 | 검수에서 실행: 첫 실행에 모두 통과 | 해결 |
| 1.2 | 구현 (질문) | `engagement_threshold_rad_s`에 Inf를 허용할까? | 명세가 `engagement_speed_rad_s`만 Inf 예외로 적었다 | `ModalDogClutch`가 Inf를 받으므로 (속도 조건 없음) 검수에서 허용했다. 테스트 두 줄 (Inf 허용, NaN 오류)을 더했다 | 해결 |

## 검수 (2026-12-03)

- 구현 에이전트 질문 1개 (1.2), 명세와 다른 점 5개 (내보낸 인터페이스 함수 둘, 하위 부품 포트 수 검사, Double-Sided 처음 상태 오류 문장, `build_initial_state_system`의 `linear_solver` 키워드, 1.2). 모두 받아들인다.
- `Pkg.test()` 통과 (Synchronizer 테스트 367개, 검수 추가 포함).
- 벤치마크 2488개 통과. 045 기록과 비교해 기존 줄은 모두 같다 (실행 시간 제외). 새 줄은 SYNCHRONIZER 95줄과 새 예제 구조 줄 하나다.
- 속도: 시험 측정 불합격 (0.7). 번갈아 측정은 BDF 고침 뒤에 한다.
