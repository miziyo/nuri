# 170 1D 블록 연결 화면

목표: 화면에서 블록을 끌어 놓고, 선으로 잇고, 값을 넣고, 풀고, 그래프를 본다. 에이전트는 같은 조작으로 같은 케이스 파일을 고친다.

케이스 파일 (`solver = "system"`)이 원본이다. 화면만의 정보는 블록의 자리 하나이고 `[diagram.place]`에 적는다. 풀이는 이 표를 읽지 않는다.

## 이름

- 블록 id: 회로망 부품은 `망/부품` (`net/R1`), 신호 블록은 이름 그대로 (`gain`). 케이스의 `[[block]]` 가운데 `physical_network`와 `electrical_network`는 블록이 아니라 부품을 담는 망이다.
- 단자: `{"block": id, "side": "port" | "input" | "output", "index": 1부터}`. 이름이 아니라 번호를 쓴다.
- 분야 이름: `electrical`, `translational`, `translational_position`, `rotational`, `rotational_angle`, `thermal`, `magnetic`, `isothermal_liquid`, `hydraulic`, `thermal_liquid`, `gas`, `moist_air`, `moist_air_source`, `two_phase`, `signal`. 짝 절점 (꼬리가 있는 포트)은 앞의 포트에 합쳐 하나로 센다.

## block_catalog

```json
{"count": 690, "groups": [{"name": "electrical", "title": "전기", "blocks": [
  {"type": "resistor", "model": "", "kind": "component", "label": "저항", "text": "첫 문장",
   "ports": [{"name": "+", "domain": "electrical"}], "inputs": [{"name": "u", "unit": "V"}], "outputs": [],
   "values": [{"key": "R", "default": 1.0, "unit": "Ω", "text": "", "required": false, "choices": []}]}]}]}
```

`kind`는 `component`나 `block`이다. `default`를 모르면 `null`이다. 신호 블록에서 꼭 적어야 하는 키에는 `initial` (새로 놓을 때 쓸 값)이 있다.
Julia 함수: `block_catalog() -> Vector{JsonRecord}` (모든 블록, 미리 컴파일할 때 한 번 계산), `block_shape(params::AbstractDict) -> BlockShape` (케이스의 표 하나. `type`과 값이 들어 있다. 만들 수 없으면 `ArgumentError`), `catalog_entry(type, model="") -> JsonRecord 또는 nothing`.

## diagram_read

```json
{"path": "cases/rc.toml", "revision": "…", "name": "rc",
 "blocks": [{"id": "net/R", "name": "R", "type": "resistor", "model": "", "kind": "component", "label": "저항",
   "place": [x, y, turn], "placed": true, "values": {"R": 2.0}, "ports": […], "inputs": […], "outputs": […], "problem": ""}],
 "wires": [{"kind": "port", "domain": "electrical", "node": "a", "network": "net", "ends": [단자, 단자, 단자]},
           {"kind": "signal", "from": 단자, "to": 단자}],
 "grounds": [단자, …], "simulation": {"t_end": 1.0, "n_steps": 200, "method": "bdf"},
 "problems": [{"block": id 또는 "", "message": "사람이 읽는 글"}]}
```

- `place`는 블록의 가운데 (격자 20의 배수인 px)와 시계 방향 회전 (0, 90, 180, 270)이다. 자리가 없는 케이스는 저절로 늘어놓고 `placed`가 `false`다.
- `grounds`: 케이스에서 `ground` 절점에 이은 포트.
- `problems`: 풀 수 없는 까닭. 이어지지 않은 신호 입력, 다른 분야의 연결, 만들 수 없는 블록, 빠진 `simulation` 값. 비어 있는 포트는 문제가 아니라 그냥 둔다 (풀 수 없는 경우만 적는다).

## diagram_edit

`changes`의 원소는 다음 가운데 하나다.

| 바꾸기 | 뜻 |
|---|---|
| `{"add": "resistor", "model": "", "place": [x, y, 0], "values": {…}, "name": "R1"}` | 블록을 놓는다. `name`이 없으면 짓는다. 회로망 부품은 첫 망에 넣고, 망이 없으면 `net`을 만든다. 케이스에는 `values`에 준 값과 꼭 필요한 값만 적는다 |
| `{"remove": id}` | 블록과 거기 이은 신호 선을 지운다 |
| `{"move": id, "place": [x, y, turn]}` | 옮기거나 돌린다 |
| `{"set": id, "key": "R", "value": 3.0}` | 값을 바꾼다. `null`이면 지워서 기본값으로 |
| `{"rename": id, "name": "R2"}` | 이름을 바꾼다. 자리와 선이 따라간다 |
| `{"connect": [단자, 단자]}` | 포트끼리는 절점을 합치고, 출력과 입력은 신호 선을 잇는다 (입력에 있던 선은 바뀐다). 둘째가 `"ground"`이면 기준 절점에 잇는다 |
| `{"disconnect": 단자}` | 포트는 새 절점으로 떼고, 입력은 선을 지운다 |
| `{"simulation": {"t_end": 2.0}}` | 풀이 설정을 바꾼다. 값이 `null`이면 지운다 |

답은 `diagram_read`와 같고 `added` (새 블록 id의 목록)가 더 있다. 고친 뒤에는 `[[connection]]`의 망 신호 번호를 다시 매긴다. 한 번의 `diagram_edit`은 `case_undo` 한 번으로 되돌아간다. 주석과 순서는 되도록 지킨다.

## 결과

`result_read`의 `series`에 블록의 신호 출력마다 하나가 있다: `{"name": "net/S:1", "unit": "rad/s", "along": "time", "along_unit": "s", "along_values": […], "values": […]}`. 이름은 `블록 id:출력 번호`다. `quantities`에는 같은 이름의 마지막 값이 있다.

## 화면

`app.diagram` (`web/diagram.js`): `path`, `data` (위의 답, 1D 케이스가 아니면 `null`), `selected` (블록 id의 `Set`), `catalog()` (약속: 조작의 답), `edit(...changes)` (약속: 답 또는 `null`), `undo()`, `select(ids)`, `block(id)`, `entry(block)` (목록의 항목), `addBlock(entry, place)`. 알림: `app.on('diagram')` (내용이 바뀜), `app.on('diagram-selection')`.
패널: `blocks` (블록 고르기), `block` (고른 블록의 값), `simulation` (풀이 설정과 풀기), `graph` (시간 그래프). 블록을 끌 때의 자료 종류는 `application/x-nuri-block`, 내용은 `{"type", "model"}`의 JSON이다. 다른 케이스를 열면 `layout.setAbsent`로 감춘다.

## 합격 기준

1. 목록이 등록된 모든 블록을 담고, 만들 수 있는 블록의 포트 수가 풀이가 읽는 `nodes`의 수와 같다.
2. `examples/`의 모든 1D 케이스를 읽을 수 있고, 아무것도 바꾸지 않는 고치기 (블록 하나 옮기기)를 한 뒤에 결과가 같다.
3. 부품을 앞에 넣고 빼도 신호 선이 같은 블록의 같은 단자에 남는다.
4. 브라우저에서 빈 그림에 전원, 저항, 축전기, 전압 센서를 놓고 이어 풀면, 축전기 전압이 V(1 − e^(−t/RC))와 1e-4 안에서 같다.
