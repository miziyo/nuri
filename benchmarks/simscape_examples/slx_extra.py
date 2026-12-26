"""Extract bus signal names and Stateflow charts from .slx / .mdl (OPC text) without MATLAB.

usage: python3 -I slx_extra.py <out folder> <product> <model file>...
writes <product>-bus.txt and <product>-charts.txt
"""
import os
import re
import sys
import zipfile
import xml.etree.ElementTree as ET


def load_parts(path):
    if path.endswith(".slx"):
        with zipfile.ZipFile(path) as z:
            return {n: z.read(n) for n in z.namelist() if n.endswith(".xml")}
    text = open(path, encoding="utf8").read()
    parts = {}
    for chunk in text.split("__MWOPC_PART_BEGIN__ ")[1:]:
        head, _, body = chunk.partition("\n")
        if head.strip().endswith(".xml"):
            parts[head.strip().lstrip("/")] = body.split("__MWOPC_PACKAGE_END__")[0].strip().encode("utf8")
    return parts


def props(element):
    return {p.get("Name"): (p.text or "") for p in element.findall("P")}


def one_line(text):
    return " ".join(text.split())


class Model:
    def __init__(self, path):
        self.name = os.path.splitext(os.path.basename(path))[0]
        self.parts = load_parts(path)
        self.blocks = {}    # key (system, sid) -> dict
        self.sources = {}   # (system, sid, input port) -> (sid, output port, line name)
        self.outnames = {}  # (system, sid, output port) -> line name
        self.children = {}  # system -> {(type, port number): sid}
        self.owner = {}     # system -> (parent system, sid)
        self.gotos = {}     # tag -> [(system, sid, visibility)]
        self.read_system("system_root", self.name)

    def read_system(self, system, path):
        root = ET.fromstring(self.parts[f"simulink/systems/{system}.xml"])
        self.children[system] = {}
        for b in root.findall("Block"):
            p, sid, kind = props(b), b.get("SID"), b.get("BlockType")
            # Simulink escapes "/" inside a block name as "//"
            full = path + "/" + one_line(b.get("Name")).replace("/", "//")
            self.blocks[system, sid] = {"type": kind, "path": full, "p": p, "system": system, "sid": sid}
            if kind in ("Inport", "Outport"):
                # a bus element port keeps its port number and element name in a List
                face = b.find("List[@ListType='InterfaceData']")
                face = props(face) if face is not None else {}
                p["_port"] = int(face.get("PortNumber") or p.get("Port", "1"))
                p["_element"] = face.get("Element", "")
                p["_portname"] = face.get("PortName", "")
                self.children[system].setdefault((kind, p["_port"]), []).append(sid)
            if kind == "Goto":
                self.gotos.setdefault(p.get("GotoTag", "A"), []).append((system, sid, p.get("TagVisibility", "local")))
            ref = b.find("System")
            if ref is not None and ref.get("Ref"):
                self.blocks[system, sid]["inner"] = ref.get("Ref")
                self.owner[ref.get("Ref")] = (system, sid)
                self.read_system(ref.get("Ref"), full)
        for line in root.findall("Line"):
            p = props(line)
            if "Src" not in p or "#out:" not in p["Src"]:
                continue
            sid, port = p["Src"].split("#out:")
            name = one_line(p.get("Name", ""))
            self.outnames[system, sid, int(port)] = name
            for e in line.iter():
                if e.tag == "P" and e.get("Name") == "Dst" and "#in:" in (e.text or ""):
                    dst, dport = e.text.split("#in:")
                    self.sources[system, dst, int(dport)] = (sid, int(port), name)

    def upstream(self, system, sid, port, depth=0):
        """Step through one virtual block. Returns the (system, sid, port) that drives it, or None."""
        b = self.blocks.get((system, sid))
        if b is None:
            return None
        if b["type"] == "From":
            tag = b["p"].get("GotoTag", "A")
            found = self.gotos.get(tag, [])
            local = [g for g in found if g[0] == system] or [g for g in found if g[2] != "local"]
            if not local:
                return None
            return self.driver(local[0][0], local[0][1], 1)
        if b["type"] == "Inport" and system in self.owner:
            parent, owner = self.owner[system]
            if b["p"]["_element"]:
                return None  # handled in bus() and label()
            if self.blocks[parent, owner]["p"].get("VariantControl") and parent in self.owner:
                above = self.blocks[self.owner[parent]]
                if above["p"].get("Variant") == "on":  # a variant choice takes the ports of the variant subsystem
                    return self.driver(self.owner[parent][0], above["sid"], b["p"]["_port"])
            return self.driver(parent, owner, b["p"]["_port"])
        if b["type"] == "SubSystem" and "inner" in b:
            if b["p"].get("Variant") == "on":
                choice = self.active_choice(b)
                return (choice["system"], choice["sid"], port) if choice else None
            out = self.children[b["inner"]].get(("Outport", port), [])
            if len(out) == 1 and not self.blocks[b["inner"], out[0]]["p"]["_element"]:
                return self.driver(b["inner"], out[0], 1)
        return None

    def active_choice(self, b):
        active = b["p"].get("LabelModeActiveChoice")
        kids = [c for c in self.blocks.values() if c["system"] == b["inner"] and c["type"] == "SubSystem"]
        named = [c for c in kids if active and c["p"].get("VariantControl") == active]
        return named[0] if named else None

    def element_bus(self, b, port, depth):
        """Bus built by the bus element outports of a subsystem, or None."""
        if b["type"] != "SubSystem" or "inner" not in b:
            return None
        tree = []
        for sid in self.children[b["inner"]].get(("Outport", port), []):
            element = self.blocks[b["inner"], sid]["p"]["_element"]
            if not element:
                return None
            level, parts = tree, element.split(".")
            for part in parts[:-1]:
                if part not in dict(level) or dict(level)[part] is None:
                    level.append((part, []))
                level = dict(level)[part]
            level.append((parts[-1], self.bus(self.driver(b["inner"], sid, 1), depth + 1)))
        return tree or None

    def driver(self, system, sid, port):
        s = self.sources.get((system, sid, port))
        return (system, s[0], s[1]) if s else None

    def label(self, src, depth=0):
        """Signal name at an output port. Returns (name, how it was found)."""
        if src is None or depth > 50:
            return "", "none"
        name = self.outnames.get(src, "")
        if name.startswith("<") and name.endswith(">"):
            return name[1:-1], "propagated"
        if name:
            return name, "line"
        b = self.blocks.get(src[:2])
        if b and b["type"] == "Inport" and b["p"]["_element"]:
            return b["p"]["_element"].split(".")[-1], "propagated"
        if b and b["type"] == "BusSelector":
            out = b["p"].get("OutputSignals", "").split(",")
            if src[2] <= len(out):
                return out[src[2] - 1].split(".")[-1], "propagated"
        up = self.upstream(*src)
        found, _ = self.label(up, depth + 1) if up else ("", "")
        return (found, "propagated") if found else ("", "none")

    def bus(self, src, depth=0):
        """Bus contents at an output port: list of (name, sub-bus or None), or None when not a bus or unknown."""
        if src is None or depth > 80:
            return None
        b = self.blocks.get(src[:2])
        if b is None:
            return None
        if b["type"] == "BusCreator":
            return self.creator(b, depth)
        if b["type"] in ("RateTransition", "UnitDelay", "Delay", "SignalConversion", "ZeroOrderHold", "Memory", "Switch"):
            return self.bus(self.driver(src[0], src[1], 1), depth + 1)
        if b["type"] == "BusSelector":
            tree = self.bus(self.driver(src[0], src[1], 1), depth + 1)
            out = b["p"].get("OutputSignals", "").split(",")
            return self.pick(tree, out[src[2] - 1]) if tree and src[2] <= len(out) else None
        if b["type"] == "Inport" and b["p"]["_element"] and src[0] in self.owner:
            parent, owner = self.owner[src[0]]
            tree = self.bus(self.driver(parent, owner, b["p"]["_port"]), depth + 1)
            return self.pick(tree, b["p"]["_element"]) if tree else None
        made = self.element_bus(b, src[2], depth)
        if made:
            return made
        up = self.upstream(*src)
        return self.bus(up, depth + 1) if up else None

    def origin(self, src):
        """The last block that the trace reaches. Used to explain an unknown bus."""
        for _ in range(80):
            up = self.upstream(*src) if src else None
            if not up:
                break
            src = up
        b = self.blocks.get(src[:2]) if src else None
        if b is None:
            return "no connection"
        extra = [f"{k}={one_line(b['p'][k])}" for k in ("VariableName", "OutDataTypeStr", "SourceBlock") if k in b["p"]]
        return f"from {b['type']} {b['path']}" + (f" ({', '.join(extra)})" if extra else "")

    @staticmethod
    def pick(tree, dotted):
        for part in dotted.split("."):
            tree = dict(tree or []).get(part)
        return tree

    def creator(self, b, depth=0):
        return [(n, self.bus(self.driver(b["system"], b["sid"], i + 1), depth + 1))
                for i, (n, _) in enumerate(self.creator_names(b))]

    def creator_names(self, b):
        spec = b["p"].get("Inputs", "2")
        if not spec.strip().isdigit():
            return [(x.strip().strip("'"), "Inputs") for x in spec.split(",")]
        names = []
        for i in range(1, int(spec) + 1):
            name, how = self.label(self.driver(b["system"], b["sid"], i))
            names.append((name, how) if name else (f"signal{i}", "default"))
        return names


def show(tree):
    return ", ".join(n if sub is None else f"{n}{{{show(sub)}}}" for n, sub in tree)


def has(tree, dotted):
    for part in dotted.split("."):
        if tree is None or part not in dict(tree):
            return False
        tree = dict(tree)[part]
    return True


def write_bus(m, out, count):
    for b in m.blocks.values():
        if b["p"].get("_element"):
            out.append(f"{b['path']} | BusElementPort | {b['type']} {b['p']['_port']}"
                       f" {b['p']['_portname']}.{b['p']['_element']}")
        if b["p"].get("Variant") == "on":
            out.append(f"{b['path']} | ActiveVariant | {b['p'].get('LabelModeActiveChoice', '(set by a variable)')}")
        if b["type"] == "BusCreator":
            names = m.creator_names(b)
            out.append(f"{b['path']} | InputSignalNames | {', '.join(n for n, _ in names)}")
            out.append(f"{b['path']} | (source) | {', '.join(h for _, h in names)}")
            count["creator"] += 1
        if b["type"] == "BusSelector":
            wanted = b["p"].get("OutputSignals", "")
            tree = m.bus(m.driver(b["system"], b["sid"], 1))
            out.append(f"{b['path']} | OutputSignals | {wanted}")
            out.append(f"{b['path']} | OutputAsBus | {b['p'].get('OutputAsBus', 'off')}")
            out.append(f"{b['path']} | InputSignals | "
                       + (show(tree) if tree else "(unknown) " + m.origin(m.driver(b["system"], b["sid"], 1))))
            missing = [w for w in wanted.split(",") if tree and not has(tree, w)]
            count["selector"] += 1
            count["unknown"] += tree is None
            if missing:
                count["missing"] += 1
                out.append(f"{b['path']} | (NOT FOUND in InputSignals) | {', '.join(missing)}")


def walk(element, parent, items):
    kids = element.find("Children")
    for k in kids if kids is not None else []:
        items.append((k, parent))
        if k.tag == "state":
            first = (props(k).get("labelString", "").split("\n") or [""])[0]
            walk(k, f"{parent}/{first}" if parent else first, items)


def write_charts(m, out, count):
    if "simulink/stateflow/machine.xml" not in m.parts:
        return
    machine = ET.fromstring(m.parts["simulink/stateflow/machine.xml"])
    instances = {props(i)["chart"]: props(i)["name"] for i in machine.findall("instance")}
    for child in machine.findall("machine/Children/*"):
        if child.tag not in ("chart", "data", "event"):
            continue
        if child.tag != "chart":
            out.append(f"# machine-level {child.tag}: {ET.tostring(child, encoding='unicode')}")
            continue
        chart = child
        if child.get("Ref"):
            chart = ET.fromstring(m.parts[f"simulink/stateflow/{child.get('Ref')}.xml"])
        cid, p = chart.get("id"), props(chart)
        out.append(f"## chart {m.name}/{one_line(instances.get(cid, p.get('name', '')))}")
        items = []
        walk(chart, "", items)
        code = [e for e in chart.iter("eml") if props(e).get("script")]
        out.append(f"kind: {'MATLAB Function' if 'EML' in p.get('type', '') else 'Chart'}")
        for key in ("type", "decomposition", "updateMethod", "sampleTime", "actionLanguage",
                    "executeAtInitialization", "stateMachineType"):
            if key in p:
                out.append(f"{key}: {p[key]}")
        if "updateMethod" not in p:
            out.append("updateMethod: INHERITED (not stored, default)")
        if code and "EML" in p.get("type", ""):
            for e in code:
                out += ["script:"] + ["  " + l for l in props(e)["script"].split("\n")]
        labels = {}
        for e, parent in items:
            if e.tag == "state":
                labels[e.get("SSID")] = props(e).get("labelString", "").split("\n")[0]
            if e.tag == "junction":
                labels[e.get("SSID")] = f"junction{e.get('SSID')}"
        for e, parent in items:
            q = props(e)
            where = parent or "(chart)"
            if e.tag == "state" and "EML" not in p.get("type", ""):
                out.append(f"state {e.get('SSID')} in {where} | {q.get('type')} | {q.get('decomposition')}"
                           f" | order {q.get('executionOrder', '-')}")
                out += ["  | " + l for l in q.get("labelString", "").split("\n")]
                script = [props(c)["script"] for c in e.findall("eml") if props(c).get("script")]
                for s in script:
                    out += ["  script: " + l for l in s.split("\n")]
                count["state"] += 1
            elif e.tag == "junction":
                out.append(f"junction {e.get('SSID')} in {where} | {q.get('type')}")
            elif e.tag == "transition" and "EML" not in p.get("type", ""):
                a, b = (props(e.find(t)).get("SSID") for t in ("src", "dst"))
                src = f"{labels.get(a, '?')} ({a})" if a else "(default)"
                dst = f"{labels.get(b, '?')} ({b})" if b else "(none)"
                out.append(f"transition {e.get('SSID')} in {where} | {src} -> {dst}"
                           f" | order {q.get('executionOrder', '-')}")
                out += ["  | " + l for l in q.get("labelString", "").split("\n") if l]
                count["transition"] += 1
            elif e.tag == "data":
                pr = e.find("props")
                rp = props(pr) if pr is not None else {}
                size = pr.find("array") if pr is not None else None
                rng = pr.find("range") if pr is not None else None
                out.append(f"data {e.get('name') or q.get('name')} in {where} | {q.get('scope')}"
                           f" | initial {rp.get('initialValue', '-')} | type {q.get('dataType', '-')}"
                           f" | size {props(size).get('size', '-') if size is not None else '-'}"
                           + (f" | range {props(rng)}" if rng is not None else "")
                           + (" | from workspace" if q.get("initFromWorkspace") == "1" else ""))
                count["data"] += 1
            elif e.tag == "event":
                out.append(f"event {e.get('name') or q.get('name')} in {where} | {q.get('scope')} | {q.get('trigger')}")
        count["chart"] += 1
        out.append("")


def main(folder, product, files):
    bus, charts = [], []
    keys = ("creator", "selector", "unknown", "missing", "chart", "state", "transition", "data")
    for f in sorted(files, key=os.path.basename):
        m, count = Model(f), dict.fromkeys(keys, 0)
        bus.append(f"# {m.name}")
        charts.append(f"# {m.name}")
        write_bus(m, bus, count)
        write_charts(m, charts, count)
        print(m.name, count)
    for kind, lines in (("bus", bus), ("charts", charts)):
        with open(os.path.join(folder, f"{product}-{kind}.txt"), "w", encoding="utf8") as h:
            h.write("\n".join(lines) + "\n")


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2], sys.argv[3:])
