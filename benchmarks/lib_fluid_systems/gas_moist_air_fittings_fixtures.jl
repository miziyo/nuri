# 작업 500c 기체·습공기 이음 (Elbow (G), Elbow (MA), Local Resistance (MA))의 시험 모델 G1, M1과 독립 기준해다.
# 기준해는 블록 코드를 쓰지 않고 문서 식과 단열 (전엔탈피 보존)을 이 파일에서 다시 세워 푼다.
# 모든 포트 면적이 같아서 절점 온도는 h(T) + 운동 항 = ht_I를 푼 값이고 대류 문턱 항은 사라진다.
# 물성 (밀도, 엔탈피, 점성)은 NuriNetwork의 기본 기체·습공기 함수로 읽는다.
module GasMoistAirFittingsFixtures

using NuriNetwork
using NuriSystem: BlockSystem, SineWave, add_block!, connect!

export GAS_MOIST_AIR_FITTINGS_MODELS, GAS_MOIST_AIR_FITTINGS_STEPS, GAS_MOIST_AIR_FITTINGS_END_S,
    GAS_MOIST_AIR_FITTINGS_REFERENCE_LIMITS, build_gas_moist_air_fittings_system, gas_moist_air_fittings_reference,
    gas_moist_air_fittings_simscape, gas_moist_air_fittings_relative_error

const GAS_MOIST_AIR_FITTINGS_MODELS = ("G1", "M1")
const GAS_MOIST_AIR_FITTINGS_STEPS = 100
const GAS_MOIST_AIR_FITTINGS_END_S = 1.0
# 입구 저장조 압력 u(t) = A sin(2πνt) + b (A [Pa], b [Pa], ν [Hz]). 출구 압력보다 낮은 구간 (역류)이 있다.
const FITTINGS_INPUT = (4e3, 1.21e5, 1.0)
const INLET_TEMPERATURE_K = 320.0
# 두 저장조 온도가 같아야 작은 유량의 역류 문턱·열전도 항이 기준해 (전엔탈피 보존)와 어긋나지 않는다.
const OUTLET_TEMPERATURE_K = 320.0
const OUTLET_PA = 1.2e5
const DIAMETER_M = 0.02
const AREA_M2 = π * DIAMETER_M^2 / 4
const SPECIFIC_HUMIDITY = 0.01

# 열은 DOPRI5, BDF, NDF 순이다. 각 열은 rtol 1e-6, 1e-8, 1e-10의 한계다.
# 한계는 측정값 (2026-12-17: G1 4.7e-13, M1 1.4e-14)의 4배를 유효 숫자 1개로 올린 값이다.
# G1은 유량 0 근처에서 역류 문턱 항이 두 저장조의 작은 운동 에너지 차를 섞어 반올림보다 조금 크다.
const GAS_MOIST_AIR_FITTINGS_REFERENCE_LIMITS = (
    G1=((2e-12, 2e-12, 2e-12), (2e-12, 2e-12, 2e-12), (2e-12, 2e-12, 2e-12)),
    M1=((6e-14, 6e-14, 6e-14), (6e-14, 6e-14, 6e-14), (6e-14, 6e-14, 6e-14)))

const G1_SMOOTH = (elbow_type=:smooth, diameter_m=DIAMETER_M, angle_deg=90)
const G1_MITER = (elbow_type=:miter, diameter_m=DIAMETER_M, angle_deg=45)
const M1_RESISTANCE = (forward_loss_coefficient=2.0, reverse_loss_coefficient=1.2, area_m2=AREA_M2)
const M1_ELBOW = (elbow_type=:smooth, diameter_m=DIAMETER_M, angle_deg=60)
const M1_TABULATED = (loss_spec=:tabulated, area_m2=AREA_M2,
    reynolds_table=(-2e4, -5e3, -1e3, -100, 100, 1e3, 5e3, 2e4), loss_table=(0.9, 1.0, 1.2, 1.5, 1.6, 1.3, 1.1, 1.0))

"""
    build_gas_moist_air_fittings_network(name)

G1: 사인 압력 입구 (320 K) → 유량 센서 → 부드러운 엘보 90° → 꺾인 엘보 45° → 출구 (1.2e5 Pa, 320 K). 출력: ṁ, Φ, p₂, T₂.
M1: 사인 압력 입구 (320 K, x_w 0.01) → 유량 센서 → 일정 계수 국부 저항 → 부드러운 엘보 60° → 표 국부 저항
→ 출구 (1.2e5 Pa, 320 K, x_w 0.01). 출력: ṁ, Φ, p₂, T₂, p₃, T₃. 모든 포트 면적은 π (0.02)²/4다.
"""
function build_gas_moist_air_fittings_network(name)
    network = PhysicalNetwork()
    if name == "G1"
        add_component!(network, "inlet", ReservoirG(; pressure_input=true, reservoir_temperature_K=INLET_TEMPERATURE_K,
            area_m2=AREA_M2), "n0")
        add_component!(network, "flow_sensor", FlowRateSensorG(), "n0", "n1")
        add_component!(network, "smooth", ElbowG(; G1_SMOOTH...), "n1", "n2")
        add_component!(network, "miter", ElbowG(; G1_MITER...), "n2", "n3")
        add_component!(network, "outlet", ReservoirG(; pressure_spec=:specified, reservoir_pressure_Pa=OUTLET_PA,
            reservoir_temperature_K=OUTLET_TEMPERATURE_K, area_m2=AREA_M2), "n3")
        add_component!(network, "sensor_n2", PressureTemperatureSensorG(; temperature=true), "n2")
    elseif name == "M1"
        humidity = (humidity_spec=:specific_humidity, humidity_value=SPECIFIC_HUMIDITY)
        add_component!(network, "inlet", ReservoirMA(; pressure_input=true, temperature_spec=:specified,
            reservoir_temperature_K=INLET_TEMPERATURE_K, humidity..., area_m2=AREA_M2), "n0")
        add_component!(network, "flow_sensor", FlowRateSensorMA(; energy_flow=true), "n0", "n1")
        add_component!(network, "resistance", LocalResistanceMA(; M1_RESISTANCE...), "n1", "n2")
        add_component!(network, "elbow", ElbowMA(; M1_ELBOW...), "n2", "n3")
        add_component!(network, "tabulated", LocalResistanceMA(; M1_TABULATED...), "n3", "n4")
        add_component!(network, "outlet", ReservoirMA(; pressure_spec=:specified, reservoir_pressure_Pa=OUTLET_PA,
            temperature_spec=:specified, reservoir_temperature_K=OUTLET_TEMPERATURE_K, humidity..., area_m2=AREA_M2), "n4")
        for node in ("n2", "n3")
            add_component!(network, "sensor_$node", PressureTemperatureSensorMA(; temperature=true), node)
        end
    else
        throw(ArgumentError("unknown model $name"))
    end
    return network
end

function build_gas_moist_air_fittings_system(name)
    amplitude, bias, frequency_Hz = FITTINGS_INPUT
    system = BlockSystem()
    add_block!(system, "u1", SineWave(; amplitude, bias, frequency_Hz, phase_rad=0.0))
    add_block!(system, "net", NetworkBlock(build_gas_moist_air_fittings_network(name)))
    connect!(system, ("u1", 1), ("net", 1))
    return system
end

# ---------------------------------------------------------------------------
# 독립 기준해
# ---------------------------------------------------------------------------

const GAS = NuriNetwork.DEFAULT_GAS
const AIR = NuriNetwork.DEFAULT_MOIST_AIR

gas_density(T, p) = NuriNetwork.gas_density(GAS, T, p)
# 포트의 전엔탈피 [J/kg]. 기체는 h(T) + (ṁ/(Sρ))²/2, 습공기는 h(T, x) + v|v|(ṁ/S)²/2, v = R T/p.
function total_enthalpy(kind, T, p, flow)
    if kind === :gas
        return NuriNetwork.gas_enthalpy(GAS, T) + (flow / (AREA_M2 * gas_density(T, p)))^2 / 2
    end
    volume = NuriNetwork.moist_air_gas_constant(AIR, SPECIFIC_HUMIDITY) * T / p
    return NuriNetwork.moist_air_enthalpy(AIR, T, SPECIFIC_HUMIDITY) + volume * abs(volume) * (flow / AREA_M2)^2 / 2
end

density(kind, T, p) = kind === :gas ? gas_density(T, p) :
    p / (NuriNetwork.moist_air_gas_constant(AIR, SPECIFIC_HUMIDITY) * T)

function bisect(f, lower, upper)
    f_lower = f(lower)
    for _ in 1:400
        middle = (lower + upper) / 2
        if middle == lower || middle == upper
            break
        end
        f_middle = f(middle)
        if (f_middle > 0) == (f_lower > 0)
            lower, f_lower = middle, f_middle
        else
            upper = middle
        end
    end
    return (lower + upper) / 2
end

# 전엔탈피 ht와 압력 p에서 절점 온도 T [K]를 푼다 (T에 대해 증가).
temperature_at(kind, ht, p, flow) = bisect(T -> total_enthalpy(kind, T, p, flow) - ht, 150.0, 600.0)

crane_friction(d_m) = NuriNetwork.crane_friction_factor(d_m)
smooth_loss(angle_deg) = 30 * crane_friction(DIAMETER_M) * (0.0148 * angle_deg - 3.9716e-5 * angle_deg^2)
# Crane 꺾임 표: θ = 45°에서 15 f_T.
miter_loss_45() = 15 * crane_friction(DIAMETER_M)

function table_loss(reynolds)
    grid = M1_TABULATED.reynolds_table
    values = M1_TABULATED.loss_table
    reynolds <= grid[1] && return values[1]
    reynolds >= grid[end] && return values[end]
    k = findlast(g -> g <= reynolds, grid)
    k == length(grid) && return values[end]
    return values[k] + (values[k + 1] - values[k]) * (reynolds - grid[k]) / (grid[k + 1] - grid[k])
end

viscosity(T) = NuriNetwork.moist_air_transport_mixture(AIR, AIR.air_viscosity_Pa_s, AIR.vapor_viscosity_Pa_s, T,
    SPECIFIC_HUMIDITY)

# 원소 하나의 유량 법칙 잔차 ṁ − S √(2ρ̄/K) Δp/(Δp² + Δp_lam²)^(1/4), B_lam = 0.999.
function element_residual(kind, element, pa, ta, pb, tb, flow)
    drop = pa - pb
    laminar = (pa + pb) / 2 * (1 - 0.999)
    if element === :smooth90
        loss = smooth_loss(90)
    elseif element === :miter45
        loss = miter_loss_45()
    elseif element === :smooth60
        loss = smooth_loss(60)
    elseif element === :resistance
        k_ab = M1_RESISTANCE.forward_loss_coefficient
        k_ba = M1_RESISTANCE.reverse_loss_coefficient
        loss = k_ba + (k_ab - k_ba) / 2 * (tanh(3 * drop / laminar) + 1)
    else
        mu = (viscosity(ta) + viscosity(tb)) / 2
        loss = table_loss(flow * DIAMETER_M / (AREA_M2 * mu))
    end
    mean_density = (density(kind, ta, pa) + density(kind, tb, pb)) / 2
    return flow - AREA_M2 * sqrt(2 * mean_density / loss) * drop / (drop^2 + laminar^2)^(1 / 4)
end

model_kind(name) = name == "G1" ? :gas : :moist_air
model_elements(name) = name == "G1" ? (:smooth90, :miter45) : (:resistance, :smooth60, :tabulated)

# 풍상 저장조에서 출발해 원소마다 다음 압력을 이분법으로 푼다. 절점 압력과 온도, ht를 반환한다.
function march(name, inlet_Pa, flow)
    kind = model_kind(name)
    elements = model_elements(name)
    count = length(elements) + 1
    pressures = zeros(count)
    temperatures = zeros(count)
    if flow >= 0
        ht = total_enthalpy(kind, INLET_TEMPERATURE_K, inlet_Pa, flow)
        pressures[1] = inlet_Pa
        temperatures[1] = INLET_TEMPERATURE_K
        for (i, element) in enumerate(elements)
            pa, ta = pressures[i], temperatures[i]
            residual(pb) = element_residual(kind, element, pa, ta, pb, temperature_at(kind, ht, pb, flow), flow)
            pressures[i + 1] = bisect(residual, 0.2 * pa, pa)
            temperatures[i + 1] = temperature_at(kind, ht, pressures[i + 1], flow)
        end
    else
        ht = total_enthalpy(kind, OUTLET_TEMPERATURE_K, OUTLET_PA, flow)
        pressures[count] = OUTLET_PA
        temperatures[count] = OUTLET_TEMPERATURE_K
        for i in length(elements):-1:1
            pb, tb = pressures[i + 1], temperatures[i + 1]
            residual(pa) = element_residual(kind, elements[i], pa, temperature_at(kind, ht, pa, flow), pb, tb, flow)
            pressures[i] = bisect(residual, 0.2 * pb, pb)
            temperatures[i] = temperature_at(kind, ht, pressures[i], flow)
        end
    end
    return pressures, temperatures, ht
end

function end_mismatch(name, inlet_Pa, flow)
    pressures, _, _ = march(name, inlet_Pa, flow)
    return flow >= 0 ? pressures[end] - OUTLET_PA : inlet_Pa - pressures[1]
end

function reference_outputs(name, inlet_Pa)
    if inlet_Pa >= OUTLET_PA
        flow = bisect(m -> end_mismatch(name, inlet_Pa, m), 0.0, 0.1)
    else
        flow = bisect(m -> end_mismatch(name, inlet_Pa, m), -0.1, 0.0)
    end
    pressures, temperatures, ht = march(name, inlet_Pa, flow)
    # 절점 n2는 배열 위치 2, n3은 3이다.
    if name == "G1"
        return [flow, flow * ht, pressures[2], temperatures[2]]
    end
    return [flow, flow * ht, pressures[2], temperatures[2], pressures[3], temperatures[3]]
end

"""
    gas_moist_air_fittings_reference(name)

G1, M1의 독립 기준해다. 시각마다 단열 직렬 사슬을 이분법으로 푼다 (전엔탈피는 풍상 저장조 값으로 보존).
"""
function gas_moist_air_fittings_reference(name)
    amplitude, bias, frequency_Hz = FITTINGS_INPUT
    times_s = collect(range(0.0, GAS_MOIST_AIR_FITTINGS_END_S; length=GAS_MOIST_AIR_FITTINGS_STEPS + 1))
    columns = [reference_outputs(name, amplitude * sin(2π * frequency_Hz * t) + bias) for t in times_s]
    return (times_s=times_s, outputs=reduce(hcat, columns))
end

"""
    gas_moist_air_fittings_simscape(name)

Simscape 기록 `benchmarks/data/simscape_lib_fluid_systems_gas_moist_air_fittings_<name>.csv`가 있으면 읽고, 없으면 nothing이다.
"""
function gas_moist_air_fittings_simscape(name)
    path = joinpath(dirname(@__DIR__), "data", "simscape_lib_fluid_systems_gas_moist_air_fittings_$name.csv")
    if !isfile(path)
        return nothing
    end
    header, rows... = readlines(path)
    records = Matrix{Float64}(undef, length(split(header, ',')), length(rows))
    for (i, row) in enumerate(rows)
        records[:, i] = parse.(Float64, split(row, ','))
    end
    return (times_s=records[1, :], outputs=records[2:end, :])
end

"""
    gas_moist_air_fittings_relative_error(outputs, reference)

행마다 최대 절대 오차를 그 행 기준값의 최대 크기로 나눈 값 가운데 최댓값이다. 온도 행 (짝수 행 4, 6)은 273.15 K를 뺀 값으로 잰다.
"""
function gas_moist_air_fittings_relative_error(outputs, reference)
    worst = 0.0
    for row in axes(reference, 1)
        offset = row in (4, 6) ? 273.15 : 0.0
        scale = maximum(x -> abs(x - offset), reference[row, :])
        worst = max(worst, maximum(abs, outputs[row, :] .- reference[row, :]) / scale)
    end
    return worst
end

end
