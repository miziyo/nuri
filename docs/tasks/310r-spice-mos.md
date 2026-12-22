# 310r SPICE NMOS, SPICE PMOS (Level 1, Level 3)

| Simscape 블록 | Nuri | 포트 |
|---|---|---|
| SPICE NMOS | `SpiceNMOS` (합성 `SpiceMOS`) | G, D, S, B |
| SPICE PMOS | `SpicePMOS` | G, D, S, B |

## 식 출처

MathWorks 문서 (spicenmos). ee_lib 원본은 암호화되어 있다. 문서가 길어 (약 12만 글자) WebFetch로 나눠 읽었다.
매개변수 표와 온도 의존 절은 읽은 범위에 없었다.

## 식

- Level 1: Von(v_bs) 세 구간, 차단·선형·포화, β = KP W/(L − 2 LD), VBI = VTO − γ √PHI. 역방향은 v_gd, −v_ds, v_bd.
- Level 3: I = IDS0 · ScaleVMAX · ScaleLChan · ScaleINV, VTH (η, Fs, Fn), FB, V_dsat (VMAX), Δl (KAPPA, 펀치스루),
  약반전 x_n (NFS). Fs는 SPICE3 접합 깊이 식.
- 벌크 접합: I_bd, I_bs (IS 또는 JS·AD/AS, 80 U 위 접선, GMIN).
- 전하: 겹침 (CGSO W, CGDO W, CGBO L_eff, 선형), 벌크 접합 바닥 (CBD/CBS 또는 CJ·AD/AS, MJ) + 측벽 (CJSW·PD/PS, MJSW).
  용량 고리를 다루려고 용량으로 이어진 마디 묶음의 상대 전압을 상태로 둔다.
- 저항: RD, RS, 또는 RSH·NRD, RSH·NRS. 면적 배율은 문서 식.

## 시험 모델 (`benchmarks/lib_electrical/spice_mos_fixtures.jl`)

공통 소스 회로 (사인 1 kHz + 바이어스, 원천 10 kΩ, 부하 2 kΩ, V_dd 5 V, 벌크 −1 V). M1 Level 1 정적, M2 Level 3 정적
(약반전, 속도 포화, 좁은 폭, 짧은 채널), M3 Level 1 전하 (용량 고리), M4 Level 3 전하 + 처음 조건, P1·P2 PMOS.

## 합격 기준

- DOPRI5와 BDF (rtol 1e-10)가 따로 쓴 기준해와 상대 오차 2.5e-9 안 (M4 DOPRI5는 1.5e-7, 벤치마크 주석).
- 케이스 파일 type `spice_nmos`, `spice_pmos`.
