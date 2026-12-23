"""작업 505b: Two-Phase Fluid Predefined Properties (2P)의 냉매 물성표를 CoolProp (MIT 허가)으로 만든다.

사용: pip install CoolProp && python3 generate_two_phase_tables.py
결과: 이 폴더의 two_phase_<유체>.csv (Nuri `TwoPhaseFluid`의 원자료 표).

표의 꼴은 Nuri 물 표 (`water_two_phase_raw_tables`)와 같다:
- 압력 격자: p_min … p_max 로그 등간격 60개. p_max는 임계압력의 0.9배를 넘지 않는다 (Nuri는 아임계 표만 다룬다).
- 액체 행 25개: u = u_min + (ũ + 1)(u_sat,l − u_min), ũ = −1 … 0.
- 증기 행 25개: u = u_max + (ũ − 2)(u_max − u_sat,v), ũ = 1 … 2.
- 점마다 T, v, s, ν, k, Pr를 (u, p)에서 계산한다. 액체는 액상, 증기는 기상으로 상을 정해 온도를 이분법으로 푼다.
u의 기준 상태는 CoolProp 기본값 (냉매는 IIR: 0 °C 포화 액체 h = 200 kJ/kg, s = 1 kJ/(kg·K))이다.
u_min, u_max와 압력 범위는 Simscape 블록의 범위를 따르되, 상태식 범위 (삼중점 + 1 K, T_max − 1 K) 안으로 좁힌다.
포화선과 10 kJ/kg 안으로 가까우면 40 kJ/kg 여유를 둔다 (CoolProp과 REFPROP의 기준 상태 차이).
"""
import math
import CoolProp.CoolProp as CP

# Nuri 이름: (CoolProp 이름, Simscape p_min [MPa], p_max [MPa], u_min [kJ/kg], u_max [kJ/kg]).
FLUIDS = {
    "ammonia": ("Ammonia", 0.008, 95.0, 0.0, 2000.0),
    "carbon_dioxide": ("CarbonDioxide", 0.55, 50.0, 80.0, 1500.0),
    "isobutane": ("IsoButane", 0.0001, 15.0, -100.0, 1000.0),
    "propane": ("n-Propane", 0.0001, 18.0, -180.0, 1100.0),
    "r1233zde": ("R1233zd(E)", 0.001, 9.0, 120.0, 580.0),
    "r1234yf": ("R1234yf", 0.04, 3.2, 140.0, 450.0),
    "r134a": ("R134a", 0.001, 5.5, 80.0, 510.0),
    "r22": ("R22", 0.001, 8.0, 35.0, 550.0),
    "r32": ("R32", 0.0001, 7.0, -15.0, 570.0),
    "r404a": ("R404A", 0.003, 12.0, 70.0, 620.0),
    "r407c": ("R407C", 0.001, 6.0, 50.0, 520.0),
    "r410a": ("R410A", 0.001, 6.0, 25.0, 530.0),
}
PRESSURE_POINTS = 60
LIQUID_POINTS = 25
VAPOR_POINTS = 25


def state_at(fluid, phase, T, p):
    """상을 정한 (T, p) 상태를 돌려준다."""
    fluid.specify_phase(phase)
    fluid.update(CP.PT_INPUTS, p, T)
    return fluid


def temperature_for_energy(fluid, phase, u, p, low, high):
    """u(T, p) = u를 이분법으로 푼다 (u는 T에 대해 증가)."""
    for _ in range(200):
        middle = 0.5 * (low + high)
        if state_at(fluid, phase, middle, p).umass() < u:
            low = middle
        else:
            high = middle
        if high - low < 1e-10 * high:
            break
    return 0.5 * (low + high)


def saturation(fluid, p):
    fluid.unspecify_phase()
    fluid.update(CP.PQ_INPUTS, p, 0.0)
    liquid = (fluid.T(), fluid.umass())
    fluid.update(CP.PQ_INPUTS, p, 1.0)
    vapor = (fluid.T(), fluid.umass())
    return liquid, vapor


def point(fluid, phase, T, p):
    state = state_at(fluid, phase, T, p)
    density = state.rhomass()
    entropy = state.smass()
    try:
        viscosity = state.viscosity()
        conductivity = state.conductivity()
        prandtl = state.cpmass() * viscosity / conductivity
    except ValueError:
        # 수송 물성 모델이 풀리지 않는 점은 NaN으로 두고 같은 압력 열의 가장 가까운 값으로 채운다.
        return (T, 1.0 / density, entropy, math.nan, math.nan, math.nan)
    return (T, 1.0 / density, entropy, viscosity / density, conductivity, prandtl)


def fill_missing(table):
    """NaN 칸을 같은 열 (같은 압력)의 가장 가까운 행 값으로 채우고 채운 칸 수를 돌려준다."""
    filled = 0
    rows = len(table)
    for j in range(len(table[0])):
        valid = [i for i in range(rows) if not math.isnan(table[i][j])]
        for i in range(rows):
            if math.isnan(table[i][j]):
                nearest = min(valid, key=lambda k: abs(k - i))
                table[i][j] = table[nearest][j]
                filled += 1
    return filled


def generate(name, coolprop_name, p_min_MPa, p_max_MPa, u_min_kJ, u_max_kJ):
    fluid = CP.AbstractState("HEOS", coolprop_name)
    critical_Pa = fluid.p_critical()
    triple_K = fluid.Ttriple()
    maximum_K = fluid.Tmax()
    triple_p = CP.PropsSI("P", "T", triple_K + 1.0, "Q", 0, coolprop_name)
    p_min = max(p_min_MPa * 1e6, 1.05 * triple_p)
    p_max = min(p_max_MPa * 1e6, 0.9 * critical_Pa)
    pressures = [math.exp(math.log(p_min) + (math.log(p_max) - math.log(p_min)) * j / (PRESSURE_POINTS - 1))
                 for j in range(PRESSURE_POINTS)]
    # 상태식 범위 안의 u_min, u_max.
    u_min = u_min_kJ * 1e3
    u_max = u_max_kJ * 1e3
    for p in pressures:
        u_min = max(u_min, state_at(fluid, CP.iphase_liquid, triple_K + 1.0, p).umass())
        u_max = min(u_max, state_at(fluid, CP.iphase_gas, maximum_K - 1.0, p).umass())
    # CoolProp과 REFPROP의 기준 상태가 조금 달라 Simscape 범위가 포화선에 닿으면 40 kJ/kg 여유를 둔다.
    saturated = [saturation(fluid, p) for p in pressures]
    lowest_liquid = min(liquid[1] for liquid, _ in saturated)
    highest_vapor = max(vapor[1] for _, vapor in saturated)
    triple_limit = max(state_at(fluid, CP.iphase_liquid, triple_K + 1.0, p).umass() for p in pressures)
    maximum_limit = min(state_at(fluid, CP.iphase_gas, maximum_K - 1.0, p).umass() for p in pressures)
    if u_min > lowest_liquid - 10e3:
        u_min = max(triple_limit, lowest_liquid - 40e3)
    if u_max < highest_vapor + 10e3:
        u_max = min(maximum_limit, highest_vapor + 40e3)
    tables = {key: [[0.0] * PRESSURE_POINTS for _ in range(LIQUID_POINTS + VAPOR_POINTS)] for key in
              ("T", "v", "s", "nu", "k", "Pr")}
    saturated_liquid = []
    saturated_vapor = []
    for j, p in enumerate(pressures):
        (T_l, u_l), (T_v, u_v) = saturation(fluid, p)
        saturated_liquid.append(u_l)
        saturated_vapor.append(u_v)
        for i in range(LIQUID_POINTS):
            unorm = -1.0 + i / (LIQUID_POINTS - 1)
            u = u_min + (unorm + 1.0) * (u_l - u_min)
            T = T_l if i == LIQUID_POINTS - 1 else temperature_for_energy(fluid, CP.iphase_liquid, u, p,
                                                                          triple_K + 0.5, T_l)
            for key, value in zip(("T", "v", "s", "nu", "k", "Pr"), point(fluid, CP.iphase_liquid, T, p)):
                tables[key][i][j] = value
        for i in range(VAPOR_POINTS):
            unorm = 1.0 + i / (VAPOR_POINTS - 1)
            u = u_max + (unorm - 2.0) * (u_max - u_v)
            T = T_v if i == 0 else temperature_for_energy(fluid, CP.iphase_gas, u, p, T_v, maximum_K)
            for key, value in zip(("T", "v", "s", "nu", "k", "Pr"), point(fluid, CP.iphase_gas, T, p)):
                tables[key][LIQUID_POINTS + i][j] = value
    filled = sum(fill_missing(tables[key]) for key in ("nu", "k", "Pr")) // 3
    with open(f"two_phase_{name}.csv", "w") as handle:
        handle.write(f"# {coolprop_name}, CoolProp {CP.get_global_param_string('version')} (HEOS), "
                     f"수송 물성을 이웃 값으로 채운 점 {filled}개\n")
        handle.write(f"critical_pressure_Pa,{critical_Pa!r}\n")
        handle.write(f"minimum_internal_energy_J_kg,{u_min!r}\n")
        handle.write(f"maximum_internal_energy_J_kg,{u_max!r}\n")
        handle.write("pressures_Pa," + ",".join(f"{p:.12g}" for p in pressures) + "\n")
        handle.write("saturated_liquid_energy_J_kg," + ",".join(f"{u:.12g}" for u in saturated_liquid) + "\n")
        handle.write("saturated_vapor_energy_J_kg," + ",".join(f"{u:.12g}" for u in saturated_vapor) + "\n")
        for key in ("T", "v", "s", "nu", "k", "Pr"):
            for row in tables[key]:
                handle.write(key + "," + ",".join(f"{x:.12g}" for x in row) + "\n")


if __name__ == "__main__":
    for name, arguments in FLUIDS.items():
        generate(name, *arguments)
        print(name)
