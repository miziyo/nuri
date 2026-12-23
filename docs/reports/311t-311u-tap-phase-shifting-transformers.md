# 311t·311u 보고: Tap-Changing Transformer, Phase-Shifting Transformer

- 두 블록 모두 문서에 식이 거의 없어 PC가 Simscape 단자 어드미턴스와 탭 논리를 쟀다 (PR #181의 커밋:
  `benchmarks/matlab/lib_electrical_shifting_tap_probe.m`, CSV 3개).
- 311t: 등가 회로 어드미턴스 대 측정 8e-16. 탭 논리 6가지를 블록 `next_mode`로 다시 돌려 Simscape와 같다.
  Nuri 대 기준해 DOPRI5 5.3e-11, BDF 1.9e-9. 주의: 탭 전환 시각이 기록 시각과 겹치면 기준해가 아주 짧은 구간을 풀다
  실패해서 제어 신호를 옮겼다.
- 311u: 단권 변압기. PC 보고의 누설 배분 "L N_i²/ΣN²"은 권수 제곱의 합으로 읽어야 측정과 맞았다 (12·18펄스 3e-13,
  24펄스 6.3e-11, 48펄스 7.5e-6 = 측정 한계). Nuri 대 기준해 DOPRI5 6.0e-7 (강성), BDF 1.3e-8.
- 단위 시험 311t 21개, 311u 29개. 작업 폴더 전체 시험 1930 통과, 정리 규칙 시험 12320 통과.
