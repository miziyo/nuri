"""문서 분류 XML (referencelist_example_cat.xml)과 예제 색인 (examples.xml)으로 catalog.csv를 만든다.
사용: python -I make_catalog.py <색인 폴더> <catalog.csv>"""
import csv, os, re, sys, urllib.request, collections
import xml.etree.ElementTree as ET
src, out = sys.argv[1:3]
BASE = "https://www.mathworks.com/help/releases/R2026a"
NS = "{https://www.mathworks.com/help/ref/data}"
DOCS = [("simscape", "simscape", "simscape"), ("sps", "simscape electrical", "simscapeelectrical"),
        ("sdl", "simscape driveline", "sdl"), ("hydro", "simscape fluids", "simscapefluids"),
        ("simscape-battery", "simscape battery", "simscapebattery")]
index = {}
def fetch(url, path):
    if not os.path.exists(path):
        try: open(path, "wb").write(urllib.request.urlopen(url, timeout=60).read())
        except Exception as e: print("fetch fail", url, e); return False
    return True
def load(comp):
    if comp in index: return index[comp]
    index[comp] = {}
    p = os.path.join(src, f"examples_{comp}.xml")
    if fetch(f"{BASE}/exampledata/{comp}/examples.xml", p):
        for d in ET.parse(p).getroot().iter("demoitem"):
            files = [f.text or "" for f in d.findall("file")]
            index[comp][d.findtext("source")] = dict(
                models=[f for f in files if re.search(r"\.(slx|mdl)$", f, re.I)],
                products=[x.text for x in d.findall("product")],
                alt=[x.text for x in d.findall("alternativeProduct")],
                project=[x.text for x in d.findall("project")], nfiles=len(files))
    return index[comp]
base_products = {"matlab", "simulink", "simscape"}
rows = []; seen_ids = set()
for doc, label, comp in DOCS:
    p = os.path.join(src, f"category_{doc}.xml")
    fetch(f"{BASE}/{doc}/referencelist_example_cat.xml", p)
    root = ET.parse(p).getroot()
    items = collections.OrderedDict()
    def walk(node, path):
        for ch in node:
            if ch.tag == NS + "cat":
                t = (ch.findtext(NS + "title") or "").strip()
                walk(ch, path + [t] if t else path)
            elif ch.tag == NS + "ref":
                m = re.search(r"'([^']+)'", ch.get("open_cmd") or "")
                key = m.group(1) if m else "page:" + ch.get("target", "")
                e = items.setdefault(key, dict(title=ch.get("name"), cats=[], page=ch.get("target"), type=ch.get("ex_type")))
                c = " > ".join(path[1:])
                if c and c not in e["cats"]: e["cats"].append(c)
    walk(root, [])
    print(label, "count attr", root.get("count"), "distinct", len(items), end=" ")
    for key, e in items.items():
        c, _, s = key.partition("/") if not key.startswith("page:") else ("", "", "")
        info = load(c).get(s) if s else None
        if info is None: info = dict(models=[], products=[], project=[], note="색인에 없음")
        extra = [x for x in info["products"] if x not in base_products | ({comp} if doc != "simscape" else set())]
        rows.append([label, "; ".join(e["cats"]) or "(분류 없음)", key, e["title"], ";".join(info["models"]), ";".join(extra),
                     e["type"] or "", ";".join(filter(None, info["project"])), e["page"], info.get("note", "")])
        seen_ids.add(key)
    n = 0
    for s, info in load(comp).items():
        if f"{comp}/{s}" in seen_ids: continue
        n += 1
        extra = [x for x in info["products"] if x not in base_products | ({comp} if doc != "simscape" else set())]
        rows.append([label, "(문서 예제 목록에 없음)", f"{comp}/{s}", "", ";".join(info["models"]), ";".join(extra), "", ";".join(filter(None, info["project"])), "", "examples.xml에만 있음"])
    print("index-only", n)
with open(out, "w", newline="", encoding="utf-8-sig") as f:
    w = csv.writer(f); w.writerow("product,category,example_id,title,models,extra_products,type,project,doc_page,note".split(",")); w.writerows(rows)
sim = [r for r in rows if r[0] == "simscape"]
bycat = collections.OrderedDict()
for r in sim: bycat.setdefault(r[1], []).append(r)
for c, rs in bycat.items():
    print("##", c, len(rs))
    for r in rs: print("  ", r[2], "|", r[3], "|", r[4], "|", r[5], "|", r[7], "|", r[9])
