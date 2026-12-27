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
html = (folder / "thermal_view.html.in").read_text(encoding="utf-8")
payload = json.dumps(data,ensure_ascii=False,allow_nan=False,separators=(",",":")).replace("<",r"\u003c")
assert html.count("__MODULE_RESULT__")==1
with output.open("x",encoding="utf-8",newline="\n") as stream:
    stream.write(html.replace("__MODULE_RESULT__",payload))
print("화면 데이터",len(payload),"글자",output.stat().st_size,"바이트")
