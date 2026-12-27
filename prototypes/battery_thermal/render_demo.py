"""검증한 4셀 예제와 비교 기록을 외부 통신 없는 결과 화면에 넣는다."""
from pathlib import Path
import sys
import csv
import json
import tomllib
from math import isclose

folder = Path(__file__).resolve().parent
raw = Path(sys.argv[1])
output = Path(sys.argv[2])
data = {"cases": {}}
for path in sorted(raw.glob("h*/summary.toml")):
    stats = tomllib.loads(path.read_text(encoding="utf-8"))
    assert [item["id"] for item in stats["cell"]] == ["C01", "C02", "C03", "C04", "plate"]
    fields = {item["id"]: [] for item in stats["cell"]}
    with (path.parent / "field.csv").open(encoding="utf-8", newline="") as stream:
        for row in csv.DictReader(stream):
            fields[row["part"]].append(float(row["temperature_K"]))
    assert all(len(samples) == 9*9*13 for samples in fields.values())
    for index, cell in enumerate(stats["cell"][:4]):
        assert isclose(fields[cell["id"]][6*81+4*9+4], stats["centers_K"][index], abs_tol=1e-8)
    model = (path.parent / "case.toml").read_text(encoding="utf-8")
    key = str(round(1000*stats["spacing_m"]))
    data["cases"][key] = dict(stats=stats,field=fields,input=model)
assert set(data["cases"]) == {"1", "2", "4"}
for label,name in (("gpu","gpu-nstats.json"),("mesh","mesh-stats.json"),("fv","fv03.json")):
    data[label] = json.loads((folder/name).read_text(encoding="utf-8"))
data["sim"] = [float(line.split(" ")[5]) for line in (folder/"simscape.txt").read_text(encoding="utf-8").splitlines() if line.startswith("C0")]
assert len(data["sim"]) == 4
assert all(isclose(power,cell["power_W"],abs_tol=1e-10) for power,cell in zip(data["sim"],data["cases"]["1"]["stats"]["cell"]))
responses = Path(sys.argv[4]) if len(sys.argv)>4 else folder/"osbatch1"
data["response"]={}
data["bench"]=json.loads((folder/"q-batch.json").read_text(encoding="utf-8"))
for key,entry in data["cases"].items():
    levels = {source["id"]:{part["id"]:[] for part in entry["stats"]["cell"]} for source in entry["stats"]["cell"][:4]}
    h=entry["stats"]["spacing_m"]
    with (responses/f"response-{h}.csv").open(encoding="utf-8",newline="") as fp:
        for row in csv.DictReader(fp):
            samples = levels[row["source"]][row["part"]]
            assert len(samples) == int(row["k"])*81+int(row["j"])*9+int(row["i"])
            samples.append(float(row["delta_K_W"]))
    for name,values in entry["field"].items():
        assert all(len(levels[source][name])==len(values) for source in levels)
        for idx,value in enumerate(values):
            expected = 298.15 + sum(src["power_W"]*levels[src["id"]][name][idx] for src in entry["stats"]["cell"][:4])
            assert abs(value-expected)<1e-5
    data["response"][key]=levels
data["native"] = (folder/"series4.toml").read_text(encoding="utf-8")
data["layout"] = (folder/"channel_layout.toml").read_text(encoding="utf-8")
data["channel"] = {}
data["source"] = {}
channel_path=Path(sys.argv[3]) if len(sys.argv)>3 else folder/"oscht2"
for label in ("idle","half","nominal","fast","fine"):
    entry = tomllib.loads((channel_path/(label+".toml")).read_text(encoding="utf-8"))
    assert entry["parts"] == ["C01", "C02", "C03", "C04", "plate"]
    assert abs(entry["solid_balance_W"]) < 1e-5 and abs(entry["fluid_balance_W"]) < 1e-5
    current = {"idle":0.0, "half":-6.0}.get(label,-12.0)
    size = 0.001 if label=="fine" else 0.002
    source = data["native"].replace("i0 = -12.0",f"i0 = {current}")
    if current != -12.0:
        source = source.replace("12 A 직렬 방전", "무부하" if current==0 else "6 A 직렬 방전")
    drawing = data["layout"].replace("inlet_speed_m_s = 0.01", f"inlet_speed_m_s = {entry['speed_m_s']}")
    drawing = drawing.replace("solid_spacing_m = 0.002",f"solid_spacing_m = {size}")
    assert tomllib.loads(source)["block"][0]["component"][0]["i0"] == current
    assert tomllib.loads(drawing)["channel"]["solid_spacing_m"] == size
    assert tomllib.loads(drawing)["channel"]["inlet_speed_m_s"] == entry["speed_m_s"]
    assert isclose(current**2*0.034,entry["input_W"])
    data["source"][label]=dict(circuit=source,drawing=drawing)
    data["channel"][label]=entry
trace=list(csv.DictReader((raw/"h0.001"/"trace.csv").open(encoding="utf-8",newline="")))
assert len(trace)==164 and all(float(row["current_A"])==-12.0 for row in trace)

def read_transient(run, sample):
    """같은 모듈의 과도 열해석 시각, 열수지, 좌표, 중심 온도를 대조한다."""
    import base64
    from math import isfinite, prod
    import struct

    source = (folder / "drive4.toml").read_text(encoding="utf-8")
    circuit = tomllib.loads(source)
    demand = circuit["block"][-1]
    assert circuit["case"]["solver"] == "system"
    assert demand["durations"] == [60.0, 180.0, 60.0, 300.0]
    assert demand["y_start"] == [0, -12, -12, 0] and demand["y_end"] == [-12, -12, 0, 0]
    case_text = (run / "case.toml").read_text(encoding="utf-8")
    case = tomllib.loads(case_text)
    steady = tomllib.loads(sample["input"])
    assert case["case"]["solver"] == "heat3d_transient"
    for key in ("boundary", "contact", "probe"):
        assert steady[key] == case[key]
    time = case["time"]
    assert (time["end_time"], time["time_step"], time["initial_temperature"]) == (600.0, 1.25, 298.15)
    names = [cell["name"] for cell in case["part"]]
    assert names == ["C01", "C02", "C03", "C04", "plate"]
    for old, new in zip(steady["part"], case["part"], strict=True):
        assert all(old[key] == new[key] for key in ("name", "geometry", "mesh"))
        assert old["material"]["conductivity"] == new["material"]["conductivity"]
        prefix = "plate_" if new["name"] == "plate" else "cell_"
        for key, suffix in (("density", "_kg_m3"), ("specific_heat", "_J_kgK")):
            assert new["material"][key] == circuit["thermal_inertia"][prefix + key + suffix]
    history = (run / "history.csv").read_text(encoding="utf-8")
    rows = [{k: float(v) for k, v in line.items()} for line in csv.DictReader(history.splitlines())]
    times = [row["time_s"] for row in rows]
    assert times == sorted(set(times)) and times[0] == 0 and times[-1] == time["end_time"]
    assert set(range(0, 601, 5)).issubset(times)
    for row in rows:
        assert all(isfinite(value) for value in row.values())
        assert isclose(row["input_W"], sum(row[name + "_heat_W"] for name in names), abs_tol=1e-9)
        assert isclose(row["maximum_K"], max(row[name + "_peak_K"] for name in names), abs_tol=1e-9)
        assert abs(row["input_J"] - row["stored_J"] - row["cooling_J"] - row["balance_J"]) < 1e-8
        t = row["time_s"]
        amps = max(0, min(t / 5, 12, (300 - t) / 5))
        for name in names[:4]:
            assert abs(row[name + "_current_A"] + amps) < 1e-8
    for part in case["part"][:4]:
        profile = part["source"]["time_profile"]
        volume = prod(part["geometry"]["shapes"][0]["size"])
        watts = volume * part["source"]["volumetric"]
        assert profile["times"] == list(range(0, 601, 5))
        for t, factor in zip(profile["times"], profile["factors"], strict=True):
            assert abs(watts * factor - rows[times.index(t)][part["name"] + "_heat_W"]) < 1e-8

    # 원본 표본을 반올림하지 않고 x, y, z 순서로 64비트씩 묶는다.
    samples = [[] for _ in times]
    with (run / "field.csv").open(encoding="utf-8", newline="") as stream:
        table = csv.reader(stream)
        header = next(table)
        assert header[:4] == ["part", "x_m", "y_m", "z_m"] and list(map(float, header[4:])) == times
        for index, line in enumerate(table):
            part_index, node = divmod(index, 9 * 9 * 13)
            cell = sample["stats"]["cell"][part_index]
            assert line[0] == cell["id"] and len(line) == 4 + len(rows)
            for dim, fraction in enumerate(((node % 9)/8, (node//9 % 9)/8, (node//81)/12)):
                expected = cell["center_m"][dim] + (fraction - 0.5) * cell["size_m"][dim]
                assert abs(float(line[dim + 1]) - expected) < 1e-10
            for frame, value in enumerate(map(float, line[4:])):
                assert isfinite(value) and value <= rows[frame][line[0] + "_peak_K"] + 1e-7
                if node == 6*81 + 4*9 + 4:
                    assert abs(value - rows[frame][line[0] + "_center_K"]) < 1e-7
                samples[frame].append(value)
    count = len(names) * 9 * 9 * 13
    assert all(len(field) == count for field in samples)
    frames = [base64.b64encode(struct.pack(f"<{count}d", *field)).decode("ascii") for field in samples]
    return dict(rows=rows, frames=frames, source=source, input=case_text, csv=history)


if len(sys.argv) > 5:
    data["transient"] = read_transient(Path(sys.argv[5]), data["cases"]["2"])
html = (folder / "thermal_view.html.in").read_text(encoding="utf-8")
payload = json.dumps(data,ensure_ascii=False,allow_nan=False,separators=(",",":")).replace("<",r"\u003c")
assert html.count("__MODULE_RESULT__")==1
with output.open("x",encoding="utf-8",newline="\n") as stream:
    stream.write(html.replace("__MODULE_RESULT__",payload))
print("화면 데이터",len(payload),"글자",output.stat().st_size,"바이트")
