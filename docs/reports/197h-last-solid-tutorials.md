# 197h 보고서: 남은 입체 기본 예제 3개

명세 파일은 없다. `docs/structural-tutorials.md`에서 "아직 풀지 않음"이던 예제를 풀었다. 솔버의 코드는 바꾸지 않았다.

## 구현한 것

- 케이스 `nafems_le11`, `notched_angle_bend` (FreeCAD `gmsh_adaptive`), `thin_plate_pull` (FreeCAD `mystran_plate`)과 CalculiX 기준.
- 벤치마크 `bench_solid3d_tutorials.jl`에 세 케이스를 더했다.

## 테스트 결과

세 케이스를 벤치마크의 한계로 확인했고 모두 통과했다. 솔버 코드가 그대로라서 다른 시험은 정리 규칙 검사만 돌렸다.

NAFEMS LE11, 점 A의 σzz (목표 −105 MPa):

| | 값 (MPa) |
|---|---|
| Nuri, 요소 100 mm | −106.2 |
| Nuri, 요소 70 mm | −106.0 |
| Nuri, 요소 50 mm | −105.9 |
| CalculiX, 절점 18,509개 | −105.1 |
| CalculiX, 절점 48,146개 | −105.2 |
| CalculiX, 절점 121,098개 | −105.3 |

두 툴은 격자를 줄이면 서로 가까워진다. 가장 가는 격자에서 차이는 0.6 %다.

| 케이스 | 요소 크기 | 가장 큰 차이 |
|---|---|---|
| `notched_angle_bend` | 1.6 mm, 1.1 mm | 0.75 %, 0.28 % |
| `thin_plate_pull` | 0.6 mm, 0.3 mm | 0.33 %, 0.12 % |

`thin_plate_pull`은 요소가 판의 두께보다 두 배 커도 (0.6 mm) 0.33 % 안이다. 판을 면 방향으로 당기는 문제라서 그렇다. 얇은 판의 굽힘은 여기서 확인하지 않았다.

`gmsh_adaptive`의 원래 목적은 응력에 따라 요소를 나누는 것이다. `[mesh] stress_refinement = true`로 요소 3 mm에서 시작하면 두 번 나누고 멈춘다. 최대 응력의 변화는 +1.4 %, +1.2 %다. 고정 면의 모서리는 이론 응력이 무한대라서 최대 응력에서 뺀다. 뺀 구역의 경계가 최대라서 경고가 나온다.

## 명세와 다른 점

없음 (명세 파일 없음).

## 겪은 문제

| 문제 | 원인 | 해결 |
|---|---|---|
| LE11의 치수가 저장소에 없었다 | 원본 NAFEMS 문서는 공개되어 있지 않다 | 공개된 두 검증 설명서 ([FEATool](https://featool.com/doc/Structural_Mechanics_07_temperature_loading1), [Ansys VMLSB2-LE11](https://ansyshelp.ansys.com/public/views/secured/corp/v261/en/ans_vm/vmlsb2le11186txt.html))의 치수가 반올림 안에서 같음을 확인했다. CalculiX로 풀어 목표 응력과 0.3 % 차이임을 확인했다 |

## 질문

없음.
