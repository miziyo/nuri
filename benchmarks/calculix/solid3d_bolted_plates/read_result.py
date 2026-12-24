"""CalculiX 결과 (.frd, .dat)에서 볼트로 조인 판의 변위, 볼트의 응력, 접촉을 읽는다.

사용법: python3 read_result.py <이름>   (<이름>.inp, <이름>.frd, <이름>.dat을 읽는다)
변위는 µm, 응력은 MPa, 힘은 N이다. 힘과 넓이는 절반 모형의 값에 2를 곱한 전체의 값이다.
"""
import math
import sys

name = sys.argv[1]
POINTS = {"lower_end": ("LOWER", (100, 0, 0)), "lower_middle": ("LOWER", (50, 0, 0)), "upper_end": ("UPPER", (100, 0, 16)),
          "upper_middle": ("UPPER", (50, 0, 16)), "upper_left": ("UPPER", (0, 0, 16)), "head1": ("BOLT1", (20, 0, 22)),
          "head2": ("BOLT2", (80, 0, 22)), "tip1": ("BOLT1", (20, 0, -12)), "tip2": ("BOLT2", (80, 0, -12))}

# 부품마다 쓰는 절점.
members, current, mode = {}, None, None
elements, sets = {}, {}
pending = []
for line in open(name + ".inp", encoding="ascii"):
    if line.startswith("*"):
        words = [word.strip() for word in line.strip().split(",")]
        mode = words[0]
        current = words[-1].split("=")[-1]
    elif mode == "*ELEMENT":
        pending += [int(word) for word in line.replace(",", " ").split()]
        if not line.rstrip().endswith(","):
            elements[pending[0]] = pending[1:]
            pending = []
    elif mode == "*ELSET":
        sets.setdefault(current, []).extend(int(word) for word in line.replace(",", " ").split())
for part, numbers in sets.items():
    members[part] = {n for number in numbers for n in elements[number]}

steps, position, block = [], {}, None
for line in open(name + ".frd", encoding="ascii"):
    if line.startswith("    2C"):
        block = position
    elif line.startswith("  100CL"):
        moment = float(line[12:24])
        if not steps or steps[-1]["time"] != moment:
            steps.append({"time": moment})
    elif line.startswith(" -4"):
        block = steps[-1].setdefault(line.split()[1], {})
    elif line.startswith(" -3"):
        block = None
    elif line.startswith(" -1") and block is not None:
        text = line.rstrip("\n")
        block[int(text[3:13])] = [float(text[13 + 12 * i:25 + 12 * i]) for i in range((len(text) - 13) // 12)]


# .dat: 단계의 끝마다 조인 길이와 접촉력.
contacts, shortenings = {}, {}
lines = [line.strip() for line in open(name + ".dat", encoding="ascii") if line.strip()]
for k, line in enumerate(lines):
    moment = round(float(line.split()[-1]), 6) if "and time" in line else None
    if line.startswith("displacements"):
        shortenings[moment] = [float(lines[k + a].split()[1]) for a in (1, 2)]
    elif line.startswith("statistics"):
        words = line.replace(",", " ").split()
        x, _, z = [float(word) for word in lines[k + 2].split()[:3]]
        area_line = lines[lines.index("area,  normal force (+ = tension) and shear force (size)", k) + 1]
        area, normal, _ = [float(word) for word in area_line.split()]
        contacts.setdefault(moment, {})[f"{words[4]}-{words[7]}"] = {"x": x, "z": z, "area": area, "normal": normal}


def von_mises(s):
    return math.sqrt(((s[0] - s[1])**2 + (s[1] - s[2])**2 + (s[2] - s[0])**2) / 2 + 3 * (s[3]**2 + s[4]**2 + s[5]**2))


def nearest(point, among):
    return min(among, key=lambda n: math.dist(position[n], point))


for label, moment in (("preload", 2.0), ("pulled", 3.0)):
    step = next((s for s in steps if abs(s["time"] - moment) < 1e-6), None)
    if step is None:
        continue
    print(f"== {label}")
    for key, (part, point) in POINTS.items():
        n = nearest(point, members[part])
        assert math.dist(position[n], point) < 1e-3, (key, position[n])
        print(f"{key:13s} ux {1e3 * step['DISP'][n][0]:9.4f}  uz {1e3 * step['DISP'][n][2]:9.4f}")
    # 볼트를 자른 자리 (z = 8 mm)의 요소에서는 조인 길이가 절점 변위에 섞인다.
    everywhere = members["LOWER"] | members["UPPER"] | {n for bolt in ("BOLT1", "BOLT2") for n in members[bolt] if not 7 < position[n][2] < 11}
    largest = max(everywhere, key=lambda n: math.hypot(*step["DISP"][n]))
    print(f"largest displacement {1e3 * math.hypot(*step['DISP'][largest]):.4f} at {position[largest]}")
    for pair, contact in contacts[moment].items():
        print(f"{pair:22s} force x {2 * contact['x']:9.2f}  z {2 * contact['z']:10.2f}  area {2 * contact['area']:7.2f}  mean pressure {abs(contact['normal']) / contact['area']:7.2f}")
    print("bolt shortenings", ", ".join(f"{1e3 * value:.3f}" for value in shortenings[moment]))
    for bolt, x in (("BOLT1", 20.0), ("BOLT2", 80.0)):
        for z in (4, 8, 12):
            values = [step["STRESS"][nearest((x + side * 5, 0, z), members[bolt])] for side in (-1, 1)]
            print(f"{bolt} z={z:2d}: szz at -x, +x surface {values[0][2]:8.2f} {values[1][2]:8.2f}, von Mises {von_mises(values[0]):8.2f} {von_mises(values[1]):8.2f}")
        for away in (2.0, 3.25, 4.5):
            # 머리 밑과 너트 끝의 모서리에서 멀리 떨어진 자리만 본다.
            inside = [n for n in members[bolt] if min(math.hypot(math.hypot(position[n][0] - x, position[n][1]) - 5, position[n][2] - z) for z in (16, 0, -8)) > away]
            top = max(inside, key=lambda n: von_mises(step["STRESS"][n]))
            print(f"{bolt} largest von Mises more than {away} mm from the corners {von_mises(step['STRESS'][top]):.2f} at {position[top]}")
    for part in ("LOWER", "UPPER"):
        # 볼트가 누르는 자리의 끝에서 떨어진 곳.
        inside = [n for n in members[part] if min(abs(math.hypot(position[n][0] - x, position[n][1]) - r) for x in (20, 80) for r in (5.5, 8.0, 8.5)) > 3.25]
        top = max(inside, key=lambda n: von_mises(step["STRESS"][n]))
        print(f"{part} largest von Mises away from the seats {von_mises(step['STRESS'][top]):.2f} at {position[top]}")
