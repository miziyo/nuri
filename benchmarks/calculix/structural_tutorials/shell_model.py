"""껍질로 된 구조를 CalculiX의 S8R 요소로 푸는 작은 틀. 길이는 m, 힘은 N이다."""
import math
import os
import re
import subprocess

import numpy as np


class ShellModel:
    """사각형 격자로 나눈 껍질. 면마다 이름, 층의 목록 [(두께, 재료 이름)]을 준다. 첫 층은 법선의 반대쪽에 있다."""

    def __init__(self, element="S8R"):
        self.element = element
        self.nodes = []
        self.numbers = {}
        self.elements = []
        self.parts = {}
        self.materials = {}
        self.fixed = []
        self.moved = []
        self.steps = []

    def node(self, place):
        key = tuple(round(value, 9) for value in place)
        if key not in self.numbers:
            self.nodes.append(np.array(place, float))
            self.numbers[key] = len(self.nodes) - 1
        return self.numbers[key]

    def add_grid(self, name, shape, u_values, v_values, layers):
        """shape(u, v)는 자리다. u_values와 v_values는 요소의 경계다. 법선은 ∂x/∂u × ∂x/∂v이다."""
        first = len(self.elements)
        for v0, v1 in zip(v_values[:-1], v_values[1:]):
            for u0, u1 in zip(u_values[:-1], u_values[1:]):
                um, vm = (u0 + u1) / 2, (v0 + v1) / 2
                corners = [(u0, v0), (u1, v0), (u1, v1), (u0, v1), (um, v0), (u1, vm), (um, v1), (u0, vm)]
                self.elements.append([self.node(shape(u, v)) for u, v in corners])
        old = self.parts.get(name, ([], layers))[0]
        self.parts[name] = (old + list(range(first, len(self.elements))), layers)

    def pick(self, test):
        return [k for k, place in enumerate(self.nodes) if test(place)]

    def solve(self, path, loads, contact=None, nonlinear=False):
        """loads는 단계에 적을 줄. (변위 N×3, 받침의 힘 N×3, 적분점의 응력 {요소: 점마다 6개})를 돌려준다."""
        with open(path + ".inp", "w") as deck:
            deck.write("*NODE, NSET=NALL\n" + "".join("%d, %.12e, %.12e, %.12e\n" % (k + 1, *node) for k, node in enumerate(self.nodes)))
            for name, (members, _) in self.parts.items():
                deck.write(f"*ELEMENT, TYPE={self.element}, ELSET={name}\n")
                deck.write("".join(f"{k + 1}, {', '.join(str(node + 1) for node in self.elements[k])}\n" for k in members))
            deck.write("*ELSET, ELSET=EALL\n" + "".join(f"{name}\n" for name in self.parts))
            held = sorted({node for nodes, _ in self.fixed for node in nodes})
            deck.write("*NSET, NSET=HELD\n" + "".join(f"{node + 1},\n" for node in held))
            for name, text in self.materials.items():
                deck.write(f"*MATERIAL, NAME={name}\n{text}\n")
            for name, (_, layers) in self.parts.items():
                if len(layers) == 1:
                    deck.write(f"*SHELL SECTION, ELSET={name}, MATERIAL={layers[0][1]}\n{layers[0][0]}\n")
                else:
                    deck.write(f"*SHELL SECTION, ELSET={name}, COMPOSITE\n" + "".join(f"{thickness},,{material}\n" for thickness, material in layers))
            if contact:
                first, second, stiffness = contact
                for name in (first, second):
                    deck.write(f"*SURFACE, NAME=S{name}\n" + "".join(f"{k + 1}, SPOS\n" for k in self.parts[name][0]))
                deck.write(f"*CONTACT PAIR, INTERACTION=TOUCH, TYPE=SURFACE TO SURFACE\nS{second}, S{first}\n*SURFACE INTERACTION, NAME=TOUCH\n"
                           f"*SURFACE BEHAVIOR, PRESSURE-OVERCLOSURE=LINEAR\n{stiffness}\n")
            deck.write("*BOUNDARY\n" + "".join(f"{node + 1}, {dof}, {dof}\n" for nodes, dofs in self.fixed for node in nodes for dof in dofs))
            deck.write(f"*STEP, INC=1000{', NLGEOM' if nonlinear else ''}\n*STATIC\n0.25, 1.0\n" if nonlinear else "*STEP, INC=1000\n*STATIC\n1.0, 1.0\n")
            deck.write(loads)
            deck.write("*NODE PRINT, NSET=NALL, FREQUENCY=1000\nU\n*NODE PRINT, NSET=HELD, FREQUENCY=1000\nRF\n*EL PRINT, ELSET=EALL, FREQUENCY=1000\nS\n*END STEP\n")
        result = subprocess.run(["ccx", "-i", path], capture_output=True, text=True, cwd=os.path.dirname(path) or ".", timeout=1500)
        if "Job finished" not in result.stdout or "*ERROR" in result.stdout:
            raise RuntimeError(result.stdout[-3000:])
        return self.read(path + ".dat")

    def read(self, path):
        moved, reactions, stresses = np.zeros((len(self.nodes), 3)), np.zeros((len(self.nodes), 3)), {}
        target = None
        for row in open(path):
            if "displacements" in row:
                target = moved
            elif "forces (fx" in row:
                target = reactions
            elif "stresses" in row:
                target = stresses = {}
            fields = row.split()
            if not fields or not re.fullmatch(r"\d+", fields[0]):
                continue
            if target is stresses and len(fields) >= 8:
                stresses.setdefault(int(fields[0]) - 1, []).append([float(value) for value in fields[2:8]])
            elif len(fields) == 4 and int(fields[0]) <= len(self.nodes):
                target[int(fields[0]) - 1] = [float(value) for value in fields[1:]]
        return moved, reactions, stresses

    def center(self, fields, place):
        """요소의 가운데가 `place`인 요소의 (변위, 층마다 (아랫면, 윗면)의 응력 xx yy zz xy xz yz). 응력의 축은 면에 내린 x축과 법선이다."""
        moved, _, stresses = fields
        shares = np.array([-0.25] * 4 + [0.5] * 4)
        centers = [shares @ np.array([self.nodes[node] for node in element]) for element in self.elements]
        number = int(np.argmin([np.linalg.norm(center - place) for center in centers]))
        if np.linalg.norm(centers[number] - place) > 1e-6:
            raise ValueError(f"no element center at {place}; the nearest is {centers[number]}")
        displacement = shares @ moved[self.elements[number]]
        # 적분점은 두께를 따라 층마다 S8R이 2점 (점마다 면 안의 2 × 2점), S8이 3점 (3 × 3점)이다.
        if self.element == "S8R":
            rows, spread = np.array(stresses[number]).reshape(-1, 2, 4, 6).mean(axis=2), math.sqrt(3)
        else:
            rows, spread = np.array(stresses[number]).reshape(-1, 3, 9, 6)[:, :, 4], math.sqrt(5 / 3)
        middle, half = (rows[:, 0] + rows[:, -1]) / 2, (rows[:, -1] - rows[:, 0]) / 2 * spread
        return displacement, [(low, high) for low, high in zip(middle - half, middle + half)]


STRESS_KEYS = ("xx", "yy", "zz", "xy", "zx", "yz")


def stress_fields(pair_by_layer, layer, side, keys):
    """기준 값의 이름은 Nuri의 층 번호 (첫 층이 법선 쪽)와 면 (t는 법선 쪽, b는 반대쪽)을 쓴다."""
    low, high = pair_by_layer[len(pair_by_layer) - layer]
    values = high if side == "t" else low
    return {f"{layer}{side}_{key}": float(values[STRESS_KEYS.index(key)]) for key in keys}
