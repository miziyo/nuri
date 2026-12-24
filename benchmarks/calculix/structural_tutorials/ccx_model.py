"""gmsh로 만든 형상을 CalculiX로 푸는 작은 틀. 형상은 mm, 풀이는 SI 단위 (m, N, Pa)다."""
import os
import re
import subprocess

import gmsh
import numpy as np

MM = 1e-3
# gmsh의 2차 요소 번호: (CalculiX 이름, 절점 순서를 바꾸는 표)
SOLID_TYPES = {
    11: ("C3D10", [0, 1, 2, 3, 4, 5, 6, 7, 9, 8]),
    17: ("C3D20", [0, 1, 2, 3, 4, 5, 6, 7, 8, 11, 13, 9, 16, 18, 19, 17, 10, 12, 14, 15]),
    18: ("C3D15", [0, 1, 2, 3, 4, 5, 6, 9, 7, 12, 14, 13, 8, 10, 11]),
}
# 요소 면 번호 순서로, 면마다의 꼭짓점 (CalculiX 절점 순서)
TETRAHEDRON_FACES = ((0, 1, 2), (0, 1, 3), (1, 2, 3), (0, 2, 3))
HEXAHEDRON_FACES = ((0, 1, 2, 3), (4, 5, 6, 7), (0, 1, 4, 5), (1, 2, 5, 6), (2, 3, 6, 7), (3, 0, 7, 4))
FACE_CORNERS = {"C3D10": TETRAHEDRON_FACES, "C3D20": HEXAHEDRON_FACES, "C3D20R": HEXAHEDRON_FACES}
COMPONENTS = ("ux", "uy", "uz", "xx", "yy", "zz", "xy", "yz", "zx")


class CcxModel:
    """지금 gmsh 모델의 2차 격자를 읽고 조건을 모은다."""

    def __init__(self, youngs_modulus, poisson_ratio, density=0.0, expansion=0.0, materials=None):
        gmsh.option.setNumber("Mesh.ElementOrder", 2)
        gmsh.option.setNumber("Mesh.SecondOrderIncomplete", 1)
        gmsh.option.setNumber("Mesh.HighOrderOptimize", 1)
        gmsh.model.mesh.generate(3)
        tags, coordinates, _ = gmsh.model.mesh.getNodes()
        self.position = np.zeros((int(tags.max()) + 1, 3))
        self.position[tags.astype(int)] = coordinates.reshape(-1, 3) * MM
        self.solids = []
        used = set()
        for _, volume in gmsh.model.getEntities(3):
            for kind, _, nodes in zip(*gmsh.model.mesh.getElements(3, volume)):
                name, order = SOLID_TYPES[kind]
                nodes = nodes.reshape(-1, len(order)).astype(int)
                self.solids.append((name, volume, nodes[:, order]))
                used.update(np.unique(nodes))
        self.nodes = np.array(sorted(used))
        default = (youngs_modulus, poisson_ratio, density, expansion)
        self.materials = materials or {}
        self.default_material = default
        self.fixes, self.body, self.temperature = [], [], None
        # 부피마다의 열전도율 (W/(m K)). 있으면 온도와 변위를 함께 푼다 (`solve_thermal_stress`).
        self.conductivities = {}
        # 항복 곡선. 있으면 소성 재료다 (`solve_plastic`).
        self.plastic_curve = []
        # 재료 뒤에 쓸 줄 (접촉)
        self.definitions = ""
        self.force = np.zeros_like(self.position)

    # 절점 고르기: where는 자리 (m, N×3)를 받아 참 거짓을 돌려주는 함수
    def pick(self, where):
        return self.nodes[where(self.position[self.nodes])]

    def surface_nodes(self, surfaces):
        return np.unique(np.concatenate([gmsh.model.mesh.getNodes(2, tag, True)[0] for tag in surfaces]).astype(int))

    def fix(self, nodes, components, value=0.0):
        if len(nodes) == 0:
            raise ValueError("no node to fix")
        self.fixes += [(node, component, value) for node in nodes for component in components]

    # 축 (점 a, b) 둘레의 원통 좌표에서 성분을 고정한다: 1 반지름, 2 원둘레, 3 축 방향
    def fix_cylindrical(self, nodes, a, b, components):
        self.fixes.append(("transform", nodes, a, b))
        self.fix(nodes, components)

    # 면마다의 표면력 (자리, 바깥 법선) -> Pa를 등가 절점 힘으로 바꾼다.
    def add_traction(self, surfaces, traction):
        for tag in surfaces:
            for kind, _, nodes in zip(*gmsh.model.mesh.getElements(2, tag)):
                count = gmsh.model.mesh.getElementProperties(kind)[3]
                nodes = nodes.reshape(-1, count).astype(int)
                points, weights = gmsh.model.mesh.getIntegrationPoints(kind, "Gauss4")
                shape = gmsh.model.mesh.getBasisFunctions(kind, points, "Lagrange")[1].reshape(len(weights), count)
                slope = gmsh.model.mesh.getBasisFunctions(kind, points, "GradLagrange")[1].reshape(len(weights), count, 3)
                corner = self.position[nodes]
                for q, weight in enumerate(weights):
                    area = np.cross(np.einsum("a,eai->ei", slope[q, :, 0], corner), np.einsum("a,eai->ei", slope[q, :, 1], corner))
                    size = np.linalg.norm(area, axis=1)
                    place = np.einsum("a,eai->ei", shape[q], corner)
                    normal = area / size[:, None] * self.outward(tag, place, area / size[:, None])[:, None]
                    load = traction(place, normal) * size[:, None] * weight
                    for a in range(count):
                        np.add.at(self.force, nodes[:, a], shape[q, a] * load)

    # 부피가 없는 쪽을 향하는 법선이면 +1
    def outward(self, tag, place, normal):
        volumes = gmsh.model.getAdjacencies(2, tag)[0]
        probe = place[0] / MM + 1e-3 * normal[0]
        inside = any(gmsh.model.isInside(3, volume, probe) for volume in volumes)
        return np.full(len(place), -1.0 if inside else 1.0)

    # 전체 힘을 면의 넓이에 고르게 나눈다.
    def add_force(self, surfaces, force):
        area = sum(gmsh.model.occ.getMass(2, tag) for tag in surfaces) * MM**2
        self.add_traction(surfaces, lambda x, n: np.tile(np.array(force) / area, (len(x), 1)))

    # 면의 중심 c 둘레의 토크 M: t = (J⁻¹ M) × r. 면은 축에 수직인 끝 면이거나 축 둘레의 원통이다.
    def add_torque(self, surfaces, torque, center):
        center, inertia = np.array(center), np.zeros((3, 3))
        before = self.force.copy()
        columns = []
        for axis in np.eye(3):
            self.force = np.zeros_like(before)
            self.add_traction(surfaces, lambda x, n: np.cross(axis, x - center))
            columns.append(np.cross(self.position - center, self.force).sum(axis=0))
        inertia = np.array(columns).T
        rate = np.linalg.solve(inertia, np.array(torque))
        self.force = before
        self.add_traction(surfaces, lambda x, n: np.cross(rate, x - center))

    # 선에 고르게 주는 전체 힘
    def add_line_force(self, curves, force):
        total = sum(gmsh.model.occ.getMass(1, tag) for tag in curves) * MM
        for tag in curves:
            for _, _, nodes in zip(*gmsh.model.mesh.getElements(1, tag)):
                for first, last, middle in nodes.reshape(-1, 3).astype(int):
                    part = np.array(force) * np.linalg.norm(self.position[last] - self.position[first]) / total
                    for node, share in ((first, 1 / 6), (last, 1 / 6), (middle, 4 / 6)):
                        self.force[node] += share * part

    def add_centrifugal(self, speed, center, axis):
        self.body.append(f"EALL, CENTRIF, {speed**2:.10e}, {', '.join(map(str, center))}, {', '.join(map(str, axis))}")

    def add_gravity(self, acceleration, direction):
        self.body.append(f"EALL, GRAV, {acceleration}, {', '.join(map(str, direction))}")

    def write(self, path, steps):
        with open(path, "w") as deck:
            deck.write("*NODE, NSET=NALL\n")
            for node in self.nodes:
                deck.write("%d, %.12e, %.12e, %.12e\n" % (node, *self.position[node]))
            element = 0
            for index, (name, volume, table) in enumerate(self.solids):
                deck.write(f"*ELEMENT, TYPE={name}, ELSET=PART{index}\n")
                for row in table:
                    element += 1
                    text = [str(element)] + [str(node) for node in row]
                    deck.write(", ".join(text[:11]) + (",\n" + ", ".join(text[11:]) if len(text) > 11 else "") + "\n")
            deck.write("*ELSET, ELSET=EALL\n" + "\n".join(f"PART{k}" for k in range(len(self.solids))) + "\n")
            for index, (_, volume, _) in enumerate(self.solids):
                modulus, ratio, density, expansion = self.materials.get(volume, self.default_material)
                deck.write(f"*MATERIAL, NAME=M{index}\n*ELASTIC\n{modulus}, {ratio}\n")
                if self.plastic_curve:
                    deck.write("*PLASTIC\n" + "".join(f"{stress}, {strain}\n" for stress, strain in self.plastic_curve))
                if density > 0:
                    deck.write(f"*DENSITY\n{density}\n")
                if expansion:
                    deck.write(f"*EXPANSION, ZERO=0\n{expansion}\n")
                if self.conductivities:
                    deck.write(f"*CONDUCTIVITY\n{self.conductivities[volume]}\n")
                deck.write(f"*SOLID SECTION, ELSET=PART{index}, MATERIAL=M{index}\n")
            deck.write(self.definitions)
            groups = 0
            for entry in self.fixes:
                if entry[0] == "transform":
                    groups += 1
                    deck.write(f"*NSET, NSET=T{groups}\n" + ",\n".join(map(str, entry[1])) + "\n")
                    deck.write(f"*TRANSFORM, NSET=T{groups}, TYPE=C\n{', '.join(map(str, [*entry[2], *entry[3]]))}\n")
            deck.write("*BOUNDARY\n")
            for entry in dict.fromkeys(entry for entry in self.fixes if entry[0] != "transform"):
                deck.write("%d, %d, %d, %.12e\n" % (entry[0], entry[1], entry[1], entry[2]))
            if self.temperature or self.conductivities:
                deck.write("*INITIAL CONDITIONS, TYPE=TEMPERATURE\nNALL, 0\n")
            deck.write(steps)

    # 하중을 담은 정적 단계의 본문
    def loads(self):
        text = ""
        loaded = [node for node in self.nodes if np.any(self.force[node] != 0)]
        if loaded:
            text += "*CLOAD\n" + "".join("%d, %d, %.12e\n" % (node, k + 1, self.force[node, k])
                                          for node in loaded for k in range(3) if self.force[node, k] != 0)
        if self.body:
            text += "*DLOAD\n" + "\n".join(self.body) + "\n"
        if self.temperature:
            text += "*TEMPERATURE\n" + "".join("%d, %.12e\n" % (node, self.temperature(self.position[node])) for node in self.nodes)
        return text

    def run(self, path, steps, threads=None):
        self.write(path + ".inp", steps)
        environment = dict(os.environ) if threads is None else dict(os.environ, OMP_NUM_THREADS=str(threads))
        result = subprocess.run(["ccx", "-i", path], capture_output=True, text=True, cwd=os.path.dirname(path) or ".", timeout=1500, env=environment)
        if "Job finished" not in result.stdout or "*ERROR" in result.stdout:
            raise RuntimeError(result.stdout[-3000:])

    def solve_static(self, path):
        self.run(path, "*STEP\n*STATIC\n" + self.loads() + "*NODE FILE\nU\n*EL FILE\nS\n*END STEP\n")
        return read_frd(path + ".frd", len(self.position))

    # 정상 온도와 변위를 함께 푼다. given은 (절점, 응력이 없던 온도보다 오른 온도)의 목록이고, 뒤의 것이 앞의 것을 이긴다.
    def solve_thermal_stress(self, path, given):
        rises = dict((node, rise) for nodes, rise in given for node in nodes)
        text = "*STEP\n*COUPLED TEMPERATURE-DISPLACEMENT, STEADY STATE\n1., 1.\n*BOUNDARY\n"
        text += "".join("%d, 11, 11, %.12e\n" % entry for entry in rises.items())
        self.run(path, text + "*NODE FILE\nU\n*EL FILE\nS\n*END STEP\n")
        return read_frd(path + ".frd", len(self.position))

    # 두 물체의 접촉을 큰 변형으로 푼다. slave와 master는 gmsh 면 번호의 목록, slope는 겹침 1 m마다의 압력 (Pa/m)이다.
    def solve_moving_contact(self, path, slave, master, slope, step=0.05):
        # 완전 적분 육면체는 얇은 보의 굽힘에서 뻣뻣하다.
        self.solids = [("C3D20R" if name == "C3D20" else name, volume, nodes) for name, volume, nodes in self.solids]
        self.definitions = "".join(self.element_surface(name, surfaces) for name, surfaces in (("SLAVE", slave), ("MASTER", master)))
        self.definitions += "*CONTACT PAIR, INTERACTION=TOUCH, TYPE=SURFACE TO SURFACE\nSLAVE, MASTER\n"
        self.definitions += f"*SURFACE INTERACTION, NAME=TOUCH\n*SURFACE BEHAVIOR, PRESSURE-OVERCLOSURE=LINEAR\n{slope}\n"
        self.run(path, f"*STEP, NLGEOM, INC=1000\n*STATIC\n{step}, 1., 1e-6, {step}\n" + self.loads() + "*NODE FILE, FREQUENCY=1000\nU\n*EL FILE, FREQUENCY=1000\nS\n*END STEP\n")
        return read_frd(path + ".frd", len(self.position))

    # 정적 풀이와, 격자에 넣은 단면 (gmsh 면 번호의 목록)에 걸리는 힘. 부피 side의 요소에서 잰다 (법선은 그 부피의 바깥쪽).
    def solve_section(self, path, surfaces, side):
        # 양쪽 부피의 요소를 다 넣으면 두 힘이 지워져 0이 된다.
        self.definitions = self.element_surface("CUT", surfaces, side)
        self.run(path, "*STEP\n*STATIC\n*SECTION PRINT, SURFACE=CUT, NAME=CUT\nSOF, SOM, SOAREA\n" + self.loads() + "*NODE FILE\nU\n*EL FILE\nS\n*END STEP\n")
        # 마지막 줄: 넓이, 법선 힘 (당기면 양수), 전단력, 비틀림 모멘트, 굽힘 모멘트
        area, normal, shear, torsion, bending = map(float, open(path + ".dat").read().split("bending moment (size)")[1].split()[:5])
        section = {"area": area, "normal_force": normal, "shear_force": shear, "torsion": torsion, "bending": bending}
        return read_frd(path + ".frd", len(self.position)), section

    # gmsh 면에 놓인 요소 면의 목록 (*SURFACE). side를 주면 그 부피의 요소만 넣는다.
    def element_surface(self, name, surfaces, side=None):
        chosen = np.zeros(len(self.position), bool)
        chosen[self.surface_nodes(surfaces)] = True
        text, first = f"*SURFACE, NAME={name}\n", 0
        for kind, volume, table in self.solids:
            if side is not None and volume != side:
                first += len(table)
                continue
            for number, corners in enumerate(FACE_CORNERS[kind], 1):
                for row in np.flatnonzero(chosen[table[:, corners]].all(axis=1)):
                    text += f"{first + row + 1}, S{number}\n"
            first += len(table)
        return text

    # 소성 재료로 하중을 단계로 나눠 푼다. curve는 (항복 응력 (Pa), 소성 변형률)의 목록이다. 큰 변형도 넣는다.
    def solve_plastic(self, path, curve, step=0.01):
        self.plastic_curve = curve
        # 적분점이 27개인 육면체는 부피가 변하지 않는 소성에서 뻣뻣하다.
        self.solids = [("C3D20R" if name == "C3D20" else name, volume, nodes) for name, volume, nodes in self.solids]
        self.run(path, f"*STEP, NLGEOM, INC=1000\n*STATIC\n{step}, 1., 1e-6, {step}\n" + self.loads() + "*NODE FILE, FREQUENCY=1000\nU\n*EL FILE, FREQUENCY=1000\nS\n*END STEP\n")
        return read_frd(path + ".frd", len(self.position))

    def solve_buckling(self, path, count=3):
        self.run(path, f"*STEP\n*BUCKLE\n{count}, 1e-4\n" + self.loads() + "*NODE FILE\nU\n*END STEP\n")
        text = open(path + ".dat").read()
        return [float(row.split()[1]) for row in re.findall(r"^ +\d+ +[-+\dE.]+$", text, re.M)][:count]

    def solve_frequency(self, path, count, loaded=False):
        steps = "*STEP\n*STATIC\n" + self.loads() + "*END STEP\n*STEP, PERTURBATION\n" if loaded else "*STEP\n"
        self.run(path, steps + f"*FREQUENCY\n{count}\n*END STEP\n")
        text = open(path + ".dat").read().split("P A R T I C")[0]
        rows = [row.split() for row in text.splitlines() if re.match(r"^ +\d+( +[-+\d.E]+){4} *$", row)]
        return [float(row[3]) for row in rows]

    def solve_rotating_frequency(self, path, count, speed_rad_s):
        """z축 둘레로 도는 물체: 원심력을 받은 상태의 모드에 코리올리 힘을 넣은 진동수 (Hz, 물체와 함께 도는 좌표)."""
        # CalculiX 2.21은 스레드가 4개면 같은 입력의 진동수가 돌릴 때마다 다르다 (사면체에서 많게는 십여 %). 그래서 스레드 하나로 푼다.
        # 임계 속도를 넘은 큰 변형의 정적 풀이는 격자의 작은 비대칭이 커져서 발산한다. 변형이 아주 작으므로 작은 변형으로 푼다.
        steps = f"*STEP\n*STATIC\n*DLOAD\nEALL, CENTRIF, {speed_rad_s**2:.12g}, 0., 0., 0., 0., 0., 1.\n*END STEP\n"
        steps += f"*STEP, PERTURBATION\n*FREQUENCY, STORAGE=YES\n{3 * count}\n*END STEP\n"
        self.run(path, steps + f"*STEP, PERTURBATION\n*COMPLEX FREQUENCY, CORIOLIS\n{count}\n*END STEP\n", threads=1)
        text = open(path + ".dat").read().split("E I G E N V A L U E   O U T P U T")[2].split("P A R T I C")[0]
        rows = [row.split() for row in text.splitlines() if re.match(r"^ +\d+( +[-+\d.E]+){3} *$", row)]
        return [float(row[2]) for row in rows]

    # 점의 변위와 응력: 점을 담은 요소의 절점 값을 형상 함수로 잇는다.
    def at(self, fields, point):
        local_point = np.array(point) / MM
        element, kind, nodes, u, v, w = gmsh.model.mesh.getElementByCoordinates(*local_point, 3, False)
        shape = gmsh.model.mesh.getBasisFunctions(kind, [u, v, w], "Lagrange")[1]
        values = shape @ fields[nodes.astype(int)]
        found = dict(zip(COMPONENTS, map(float, values)))
        xx, yy, zz, xy, yz, zx = values[3:]
        found["mises"] = float(np.sqrt(((xx - yy) ** 2 + (yy - zz) ** 2 + (zz - xx) ** 2) / 2 + 3 * (xy**2 + yz**2 + zx**2)))
        return found


def read_frd(path, node_count):
    """마지막 단계의 절점 변위 3개와 (요소마다의 값을 평균한) 응력 6개."""
    fields = np.zeros((node_count, 9))
    offset = None
    for line in open(path):
        if line.startswith(" -4"):
            offset = {"DISP": (0, 3), "STRESS": (3, 6)}.get(line[5:13].strip())
        elif line.startswith(" -1") and offset:
            start, count = offset
            fields[int(line[3:13]), start:start + count] = [float(line[13 + 12 * k:25 + 12 * k]) for k in range(count)]
        elif line.startswith(" -3"):
            offset = None
    return fields
