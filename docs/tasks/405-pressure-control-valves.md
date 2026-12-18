# 405 — 압력 제어 밸브 22개 (Relief, Check, Pressure-Reducing, Pressure Compensator)

## 범위

- IL: Pressure Relief, Check, Pressure-Reducing, Pressure Compensator Valve.
- H: Pressure Relief, Check, Pressure Reducing Valve, Pressure Compensator.
- G: Relief, Check, Reducing. TL: Relief, Check, Reducing, Compensator. MA: 같은 4개. 2P: Relief, Check, Reducing.
- 3방향 감압, 카운터밸런스, 파일럿 체크, 압력 보상 유량 밸브, 유량 분배 밸브는 406으로 옮긴다.

## 식의 출처 (Simscape Fluids IL 블록 문서)

- 제어 압력: 릴리프·체크 p_A − p_B 또는 p_A − p_atm, 감압 p_B − p_atm, 보상 p_X − p_Y.
- p̂ = (p_c − p_set)/Δp_range를 `smoothed_opening_fraction`으로 자른다.
- 상시 닫힘: S = p̂ (S_max − S_leak) + S_leak. 상시 열림: S = p̂ (S_leak − S_max) + S_max.
- 표: 면적 대 압력, 선형 보간, 끝값 밖은 끝값. 첫 압력이 p_set에 오도록 옮긴다.
- 열림 동역학: dS_dyn/dt = (S − S_dyn)/τ.
- 설정 압력 제어 (Ps 입력)를 지원한다.
- 유량은 404와 같다 (IL, H, 분야별 국부 조임).

## 야코비안

- 면적이 제어 압력에 따라 바뀐다. ∂ṁ/∂p_c = (∂ṁ/∂S)(dS/dp_c). ∂ṁ/∂S는 중앙 차분 (상대 간격 1e-6)이다.
- 분야별 밸브는 국부 조임 잔차를 면적 S ± δ로 두 번 더 평가한다 (임시 벡터 할당, 최적화 대상).

## 확인 대기 (.ssc, PC 큐 매개변수 CSV)

- H 블록 기본값 (설정 압력, 조절 범위, 최대 면적).
- IL 포트 A 계기압의 p_atm: 지금은 101325 Pa 고정 (유체 물성의 대기압을 쓰지 않는다).
- 체적 유량 표 매개변수화 (K = V/√Δp)와 고장 (fault) 옵션은 없다.
- G·MA 체크·릴리프의 Cv, Kv, 음속 컨덕턴스 매개변수화는 없다.

## 시험

- 면적 규칙 (선형, 매끈한 기울기, 표), IL·H 잔차와 야코비안 (제어 압력 열 포함), 열림 동역학.
- 분야별 14개: 잔차가 같은 면적 고정 국부 조임과 같고, 제어 압력 열이 전체 잔차 중앙 차분과 같다.
- 망: IL 릴리프가 펌프 압력을 설정 압력 근처로 제한, G·TL·MA·2P 체크 밸브 망이 풀린다.
- 벤치마크 P1 (IL 릴리프 + 감압), P2 (H 체크 + 릴리프): 손으로 쓴 상태 방정식 기준해.
