# 작업 320e: 냉각판 (Edge Cooling, Parallel Channels, U-shaped Channels)의 시험 모델 Q1~Q3과 기준 망을 만든다.
#
# 공통: 셀 하나 (중심 (0.05, 0.05) m, 크기 0.1 × 0.1 m) → 판 0.1 × 0.1 m, 격자 2 × 5 (Δx 0.05 m, Δy 0.02 m).
# 셀은 열 질량 0.5 kg × 900 J/(kg·K), 300 K에서 시작하고 20 W를 받는다. 물 (기본 열액체)은 300 K 저장조에서
# 질량 유량 원천 2e-3 kg/s로 fluid_in에 들어가 fluid_out에서 대기압 저장조로 나간다. 0~200 s.
# - Q1: Edge Cooling, alongX0, 한 면.
# - Q2: Parallel Channels, alongX, 채널 4, 두 면 (면 2 셀도 같은 자리, 열 질량 0.3 kg, 10 W). 판 온도는 두 시트 평균.
# - Q3: U-shaped Channels, alongX, n_p 1 (채널 2의 요소 2는 원본대로 막힌 관).
# 기준 망은 PC 원본 명세의 연결표 (관 → 마디, 판 요소 번호)를 글자 그대로 적어 기본 부품으로 손수 짓는다.
# 기준 망과 조립 블록은 같은 식이므로 차이는 부품 순서에 따른 풀이 반올림 수준이어야 한다.
module ElectricalCoolingPlatesFixtures

using NuriNetwork
using NuriSystem

export COOLING_CASE_NAMES, COOLING_CASES, cooling_case_system, cooling_reference_system, cooling_relative_error

const COOLING_CASE_NAMES = ("Q1", "Q2", "Q3")
const COOLING_CASES = Dict(
    "Q1" => (stop_s=200.0, steps=400),
    "Q2" => (stop_s=200.0, steps=400),
    "Q3" => (stop_s=200.0, steps=400))

const CENTER = (0.05, 0.05)
const SIZE = (0.1, 0.1)
const NX = 2
const NY = 5
const DX = 0.05
const DY = 0.02
const THICKNESS = 2e-3
const CONDUCTIVITY = 20.0
const DENSITY = 2500.0
const SPECIFIC_HEAT = 447.0
const MASS_FLOW = 2e-3

function cooling_plate(name)
    common = (; nx=NX, ny=NY, side1_centers_m=[CENTER], side1_sizes_m=[SIZE])
    if name == "Q1"
        return BatteryCoolingPlate(; kind=:edge, direction=:x0, common...)
    elseif name == "Q2"
        return BatteryCoolingPlate(; kind=:parallel, direction=:x, double_sided=true, common...)
    end
    return BatteryCoolingPlate(; kind=:flat, direction=:x, common...)
end

# 셀, 원천, 저장조. 출력은 판 블록 출력 뒤에 셀 온도.
function add_surroundings!(network, name)
    add_component!(network, "cell1", ThermalMass(; mass_kg=0.5, specific_heat_J_kg_K=900, initial_temperature_K=300),
        "cell1")
    add_component!(network, "heat1", HeatFlowRateSource(; heat_flow_W=20), "ground", "cell1")
    if name == "Q2"
        add_component!(network, "cell2", ThermalMass(; mass_kg=0.3, specific_heat_J_kg_K=900,
            initial_temperature_K=300), "cell2")
        add_component!(network, "heat2", HeatFlowRateSource(; heat_flow_W=10), "ground", "cell2")
    end
    add_component!(network, "inlet", ReservoirTL(; reservoir_temperature_K=300, area_m2=2e-5), "r")
    add_component!(network, "pump", FlowRateSourceTL(; source_type=:constant, mass_flow_kg_s=MASS_FLOW, area_m2=2e-5),
        "r", "in")
    add_component!(network, "outlet", ReservoirTL(; reservoir_temperature_K=300, area_m2=2e-5), "out")
    return network
end

function add_cell_sensors!(network, name)
    add_component!(network, "t_cell1", TemperatureSensor(), "cell1", "ground")
    if name == "Q2"
        add_component!(network, "t_cell2", TemperatureSensor(), "cell2", "ground")
    end
    return network
end

function cooling_case_system(name)
    network = PhysicalNetwork()
    add_surroundings!(network, name)
    side2 = name == "Q2" ? ["cell2"] : String[]
    add_component!(network, "plate", cooling_plate(name), "in", "out", ["cell1"], side2)
    add_cell_sensors!(network, name)
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    return system
end

# ---------------------------------------------------------------------------------------------------------------
# 기준 망: 연결표를 글자 그대로 쓴다.

# 셀 (0, 0)~(0.1, 0.1)은 판 전체를 덮으므로 모든 요소 w = 1이다.
const WEIGHTS = ones(NX * NY)

pipe(length_m, area_m2, diameter_m, added_length_m) = PipeTL(; length_m, area_m2, hydraulic_diameter_m=diameter_m,
    added_length_m, roughness_m=1.5e-5, initial_pressure_Pa=101325, initial_temperature_K=300)

# (이름, A, B, 판 요소 j 또는 0, 관).
function reference_pipes(name)
    if name == "Q1"
        channel = pipe(DY, 2e-5, 5e-3, 1e-3)
        # alongX0: 관 i의 H는 요소 (1, i), j = 1 + 2 (i − 1).
        return [("p1", "in", "n1", 1, channel), ("p2", "n1", "n2", 3, channel), ("p3", "n2", "n3", 5, channel),
            ("p4", "n3", "n4", 7, channel), ("p5", "n4", "out", 9, channel)]
    elseif name == "Q2"
        channel = pipe(DX, pi * 5e-3^2 / 4, 5e-3, 1e-3)
        distributor = pipe(DY, pi * 5e-3^2 / 4, 5e-3, 1.0)
        pipes = [("e1", "in", "I1", 0, distributor), ("e2", "I1", "I2", 0, distributor),
            ("e3", "I2", "I3", 0, distributor), ("e4", "I3", "I4", 0, distributor)]
        # 채널 c는 줄 iy = c, 요소 k는 (k, c), j = k + 2 (c − 1).
        for c in 1:4
            push!(pipes, ("c$(c)a", "I$c", "M$c", 1 + 2 * (c - 1), channel))
            push!(pipes, ("c$(c)b", "M$c", "O$c", 2 + 2 * (c - 1), channel))
        end
        append!(pipes, [("x4", "O4", "O3", 0, distributor), ("x3", "O3", "O2", 0, distributor),
            ("x2", "O2", "O1", 0, distributor), ("x1", "O1", "out", 0, distributor)])
        return pipes
    end
    # 폭 W = (0.1 − 0.005)/2, 높이 5e-3. 채널 1은 줄 2 (j = 3, 4), 채널 2는 줄 4 (j = 7, 8).
    width = (NY * DY - 5e-3) / 2
    area = width * 5e-3
    diameter = 2 * width * 5e-3 / (width + 5e-3)
    channel = pipe(DX, area, diameter, 1e-3)
    bend = pipe(5e-3, area, diameter, 1e-3)
    return [("f11", "in", "N1", 3, channel), ("f12", "N1", "N2", 4, channel), ("u1", "N2", "N3", 0, bend),
        ("f22", "N4", "N3", 8, channel), ("f21", "N3", "out", 7, channel)]
end

function cooling_reference_system(name)
    network = PhysicalNetwork()
    add_surroundings!(network, name)
    double = name == "Q2"
    sheet = double ? THICKNESS / 2 : THICKNESS
    pipes = reference_pipes(name)
    merged = Set(entry[4] for entry in pipes if entry[4] > 0)
    node(s, j) = double && j in merged ? "e$j" : "s$(s)e$j"
    area = DX * DY
    for s in 1:(double ? 2 : 1)
        for j in 1:(NX * NY)
            add_component!(network, "m$(s)_$j", ThermalMass(; mass_kg=area * sheet * DENSITY,
                specific_heat_J_kg_K=SPECIFIC_HEAT, initial_temperature_K=300), node(s, j))
        end
        # G = k Δx Δy / t_s, 이웃 요소 (x: j, j+1 같은 줄, y: j, j+2).
        neighbour = sheet / (CONDUCTIVITY * area)
        for iy in 1:NY
            j = 1 + 2 * (iy - 1)
            add_component!(network, "gx$(s)_$j", ThermalResistance(; resistance_K_W=neighbour), node(s, j),
                node(s, j + 1))
        end
        for j in 1:(NX * NY - NX)
            add_component!(network, "gy$(s)_$j", ThermalResistance(; resistance_K_W=neighbour), node(s, j),
                node(s, j + NX))
        end
        cell = s == 1 ? "cell1" : "cell2"
        for j in 1:(NX * NY)
            add_component!(network, "r$(s)_$j", ThermalResistance(; resistance_K_W=sheet /
                (area * CONDUCTIVITY) / WEIGHTS[j]), cell, node(s, j))
        end
    end
    for (pipe_name, left, right, element, component) in pipes
        wall = element > 0 ? node(1, element) : "$(pipe_name)_wall"
        add_component!(network, pipe_name, component, left, right, wall)
    end
    if double
        # 두 면은 Simscape처럼 두 시트의 평균 온도를 내보낸다 (docs/problems/172 3번).
        for j in 1:(NX * NY)
            add_component!(network, "T_$j", EEMeanTemperatureSensor(), node(1, j), node(2, j))
        end
    else
        for j in 1:(NX * NY)
            add_component!(network, "T1_$j", TemperatureSensor(), node(1, j), "ground")
        end
    end
    add_component!(network, "dT", PressureTemperatureSensorTL(; reference=:difference, pressure=false,
        temperature=true), "out", "in")
    add_component!(network, "dP", PressureTemperatureSensorTL(; reference=:difference, pressure=true), "out", "in")
    add_cell_sensors!(network, name)
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    return system
end

# 출력마다 따로 (최대 크기 또는 변화 폭 중 큰 값)으로 나눈 상대 오차의 최댓값.
function cooling_relative_error(result, reference)
    error = 0.0
    for row in axes(reference, 1)
        scale = max(1e-12, maximum(abs, reference[row, :]))
        error = max(error, maximum(abs, result[row, :] .- reference[row, :]) / scale)
    end
    return error
end

end
