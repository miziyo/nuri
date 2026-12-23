# 작업 505 유체 망 인터페이스 (TL-IL, 2P-TL, 2P-G, G-MA, 2P-MA)의 시험 모델 I1–I5와 독립 기준해다.
# 기준해는 블록 코드를 쓰지 않고 인터페이스 식 (압력·온도 같음, 각 쪽 전엔탈피)과 저항 법칙, 단열 연결을
# 이 파일에서 다시 세워 푼다. 물성 (밀도, 엔탈피, 2상 표, 습도)은 NuriNetwork의 기본 물성 함수로 읽는다.
module FluidInterfacesFixtures

using NuriNetwork
using NuriSystem: BlockSystem, SineWave, add_block!, connect!

export FLUID_INTERFACES_MODELS, FLUID_INTERFACES_STEPS, FLUID_INTERFACES_END_S, FLUID_INTERFACES_REFERENCE_LIMITS,
    build_fluid_interfaces_network, build_fluid_interfaces_system, fluid_interfaces_reference,
    fluid_interfaces_reference_outputs, fluid_interfaces_simscape, fluid_interfaces_relative_error

const FLUID_INTERFACES_MODELS = ("I1", "I2", "I3", "I4", "I5")
const FLUID_INTERFACES_STEPS = 100
const FLUID_INTERFACES_END_S = 1.0

# 열은 DOPRI5, BDF, NDF 순이다. 각 열은 rtol 1e-6, 1e-8, 1e-10의 한계다. 회로에 상태가 없어 풀이기와 무관하다.
# 한계는 측정값 (2026-12-23: I1 4.7e-7, I2 2.4e-10, I3 1.2e-14, I4 3.4e-11, I5 7.0e-10)의 4배를 유효 숫자 1개로 올린 값이다.
# I1은 기준해에 없는 열액체 포트 열전도 (작은 유량에서 (G/ṁ)²에 비례, t = 0.52 s의 T 2.7e-5 K)가 남는다.
const FLUID_INTERFACES_REFERENCE_LIMITS = (
    I1=((2e-6, 2e-6, 2e-6), (2e-6, 2e-6, 2e-6), (2e-6, 2e-6, 2e-6)),
    I2=((1e-9, 1e-9, 1e-9), (1e-9, 1e-9, 1e-9), (1e-9, 1e-9, 1e-9)),
    I3=((5e-14, 5e-14, 5e-14), (5e-14, 5e-14, 5e-14), (5e-14, 5e-14, 5e-14)),
    I4=((2e-10, 2e-10, 2e-10), (2e-10, 2e-10, 2e-10), (2e-10, 2e-10, 2e-10)),
    I5=((3e-9, 3e-9, 3e-9), (3e-9, 3e-9, 3e-9), (3e-9, 3e-9, 3e-9)))

# 포트 면적 [m²]. 저장조, 저항, 인터페이스가 모두 같은 면적을 써서 단열 연결의 전엔탈피가 그대로 이어진다.
const AREA_M2 = 0.01
# 오른쪽 저항: Δp = K ṁ √(ṁ² + ṁ_lam²), K = Δp_nom/ṁ_nom², ṁ_lam = 1e-3 ṁ_nom.
const NOMINAL_DROP_PA = 1000.0
const NOMINAL_FLOW_KG_S = 0.1
const LAMINAR_FRACTION = 1e-3
# 오른쪽 저장조 압력 p_R(t) = p_L + b + A sin(2πνt) (b, A [Pa], ν [Hz]). b ≠ 0이라 기록 시각에 유량이 0이 아니다.
const PRESSURE_WAVE = (200.0, 1500.0, 1.0)

# 모델별 조건: 왼쪽 저장조 압력 p_L [Pa], 왼쪽 온도 T_L [K], 오른쪽 온도 T_R [K].
const CONDITIONS = (
    I1=(left_Pa=2.0e5, left_K=330.0, right_K=0.0),
    I2=(left_Pa=3.0e5, left_K=340.0, right_K=320.0),
    I3=(left_Pa=2.0e5, left_K=440.0, right_K=440.0),
    I4=(left_Pa=2.0e5, left_K=320.0, right_K=300.0),
    I5=(left_Pa=1.2e5, left_K=420.0, right_K=410.0))
# I3은 두 저장조 온도가 같다: 기체 포트 대류의 역류 문턱 유량 (Mach_rev ρ a S)이 커서 저항 양쪽의 전엔탈피가
# 섞이므로, 온도가 다르면 작은 유량에서 단순한 전엔탈피 보존 기준해가 맞지 않는다.
# I1 계면 온도 [K]. I4는 계면 상대 습도 0.5, I5는 계면 비습도 0.02. 오른쪽 습공기 저장조 비습도는 0.005.
const INTERFACE_TEMPERATURE_K = 310.0
const RIGHT_HUMIDITY = 0.005
const I4_HUMIDITY = (humidity_spec=:relative_humidity, humidity_value=0.5)
const I5_HUMIDITY = (humidity_spec=:specific_humidity, humidity_value=0.02)

"""
    build_fluid_interfaces_network(name)

공통 배치: 왼쪽 저장조 (일정 p_L, T_L) → 왼쪽 유량 센서 (ṁ, Φ) → 인터페이스 → (습공기면 수증기 유량 센서)
→ 오른쪽 유량 저항 → 오른쪽 저장조 (압력 입력 1, T_R). 압력·온도 센서는 인터페이스 오른쪽 절점 (I1은 왼쪽 절점)에 있다.
- I1: TL (330 K) → Interface (TL-IL) (계면 310 K) → IL. 출력: ṁ, Φ, p_l, T_l.
- I2: 2P 과냉 액체 (340 K, 3e5 Pa) → Interface (2P-TL) → TL (320 K). 출력: ṁ, Φ, p_r, T_r.
- I3: 2P 과열 증기 (450 K, 2e5 Pa) → Interface (2P-G) → G (430 K). 출력: ṁ, Φ, p_r, T_r.
- I4: G (320 K, 2e5 Pa) → Interface (G-MA) (RH 0.5) → MA (300 K, x_w 0.005). 출력: ṁ, Φ, p_r, T_r, ṁ_w.
- I5: 2P 과열 증기 (420 K, 1.2e5 Pa) → Interface (2P-MA) (x_w 0.02) → MA (410 K, x_w 0.005). 출력은 I4와 같다.
"""
function build_fluid_interfaces_network(name)
    network = PhysicalNetwork()
    condition = getproperty(CONDITIONS, Symbol(name))
    resistance = (nominal_pressure_drop_Pa=NOMINAL_DROP_PA, nominal_mass_flow_kg_s=NOMINAL_FLOW_KG_S,
        laminar_fraction=LAMINAR_FRACTION)
    left = (pressure_spec=:specified, reservoir_pressure_Pa=condition.left_Pa, reservoir_temperature_K=condition.left_K,
        area_m2=AREA_M2)
    if name == "I1"
        add_component!(network, "left", ReservoirTL(; left...), "l0")
        add_component!(network, "left_flow", FlowRateSensorTL(), "l0", "l")
        add_component!(network, "interface", InterfaceTLIL(; interface_temperature_K=INTERFACE_TEMPERATURE_K,
            area_m2=AREA_M2), "l", "r")
        add_component!(network, "resistance", FlowResistanceIL(; resistance...), "r", "r3")
        add_component!(network, "right", ReservoirIL(; pressure_input=true), "r3")
        add_component!(network, "sensor", PressureTemperatureSensorTL(; temperature=true), "l")
        return network
    end
    if name in ("I2", "I3", "I5")
        add_component!(network, "left", Reservoir2P(; pressure_spec=:specified, reservoir_pressure_Pa=condition.left_Pa,
            energy_spec=:temperature, reservoir_temperature_K=condition.left_K, area_m2=AREA_M2), "l0")
        add_component!(network, "left_flow", FlowRateSensor2P(), "l0", "l")
    else
        add_component!(network, "left", ReservoirG(; left...), "l0")
        add_component!(network, "left_flow", FlowRateSensorG(), "l0", "l")
    end
    right = (pressure_input=true, reservoir_temperature_K=condition.right_K, area_m2=AREA_M2)
    if name == "I2"
        add_component!(network, "interface", Interface2PTL(; area_m2=AREA_M2), "l", "r")
        add_component!(network, "resistance", FlowResistanceTL(; resistance..., area_m2=AREA_M2), "r", "r3")
        add_component!(network, "right", ReservoirTL(; right...), "r3")
        add_component!(network, "sensor", PressureTemperatureSensorTL(; temperature=true), "r")
    elseif name == "I3"
        add_component!(network, "interface", Interface2PG(; area_m2=AREA_M2), "l", "r")
        add_component!(network, "resistance", FlowResistanceG(; resistance..., area_m2=AREA_M2), "r", "r3")
        add_component!(network, "right", ReservoirG(; right...), "r3")
        add_component!(network, "sensor", PressureTemperatureSensorG(; temperature=true), "r")
    else
        if name == "I4"
            add_component!(network, "interface", InterfaceGMA(; area_m2=AREA_M2, I4_HUMIDITY...), "l", "r")
        else
            add_component!(network, "interface", Interface2PMA(; area_m2=AREA_M2, I5_HUMIDITY...), "l", "r")
        end
        add_component!(network, "sensor", PressureTemperatureSensorMA(; temperature=true), "r")
        add_component!(network, "right_flow", FlowRateSensorMA(; mass_flow=false, vapor_flow=true), "r", "r2")
        add_component!(network, "resistance", FlowResistanceMA(; resistance..., area_m2=AREA_M2), "r2", "r3")
        add_component!(network, "right", ReservoirMA(; right..., temperature_spec=:specified,
            humidity_spec=:specific_humidity, humidity_value=RIGHT_HUMIDITY), "r3")
    end
    return network
end

function build_fluid_interfaces_system(name)
    condition = getproperty(CONDITIONS, Symbol(name))
    bias, amplitude, frequency_Hz = PRESSURE_WAVE
    system = BlockSystem()
    add_block!(system, "u1", SineWave(; amplitude, bias=condition.left_Pa + bias, frequency_Hz, phase_rad=0.0))
    add_block!(system, "net", NetworkBlock(build_fluid_interfaces_network(name)))
    connect!(system, ("u1", 1), ("net", 1))
    return system
end

# ---------------------------------------------------------------------------
# 독립 기준해
# ---------------------------------------------------------------------------

const LIQUID = NuriNetwork.DEFAULT_THERMAL_LIQUID
const GAS = NuriNetwork.DEFAULT_GAS
const AIR = NuriNetwork.DEFAULT_MOIST_AIR
const STEAM = NuriNetwork.DEFAULT_TWO_PHASE_FLUID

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

# 저항 법칙 Δp = K ṁ √(ṁ² + ṁ_lam²)의 역: ṁ² = (√(ṁ_lam⁴ + 4 (Δp/K)²) − ṁ_lam²)/2.
function resistance_flow(drop_Pa)
    coefficient = NOMINAL_DROP_PA / NOMINAL_FLOW_KG_S^2
    laminar = LAMINAR_FRACTION * NOMINAL_FLOW_KG_S
    squared = (sqrt(laminar^4 + 4 * (drop_Pa / coefficient)^2) - laminar^2) / 2
    return sign(drop_Pa) * sqrt(squared)
end

kinetic(volume, flow) = volume * abs(volume) * (flow / AREA_M2)^2 / 2

# 열액체: h = u + p/ρ (포트 대류가 나르는 값), 인터페이스 쪽 전엔탈피는 운동 항 (ṁ/(Sρ))²/2를 더한다.
liquid_density(T, p) = NuriNetwork.tl_density(LIQUID, T, p).value
liquid_enthalpy(T, p) = NuriNetwork.tl_internal_energy(LIQUID, T, p).value + p / liquid_density(T, p)
# 기체: ht = h(T) + (ṁ/(Sρ))²/2.
gas_total(T, p, flow) = NuriNetwork.gas_enthalpy(GAS, T) + kinetic(1 / NuriNetwork.gas_density(GAS, T, p), flow)
# 습공기: ht = h(T, x) + v|v|(ṁ/S)²/2, v = R(x) T/p.
air_total(T, p, x, flow) = NuriNetwork.moist_air_enthalpy(AIR, T, x) +
    kinetic(NuriNetwork.moist_air_gas_constant(AIR, x) * T / p, flow)
# 2상: T(ũ, p), v(ũ, p), ht = u + p v + v|v|(ṁ/S)²/2.
function steam_temperature(u, p)
    unorm, _, _ = NuriNetwork.two_phase_normalized_energy(STEAM, u, p)
    return NuriNetwork.two_phase_temperature(STEAM, unorm, p)
end
function steam_total(u, p, flow)
    unorm, _, _ = NuriNetwork.two_phase_normalized_energy(STEAM, u, p)
    volume = NuriNetwork.two_phase_specific_volume(STEAM, unorm, p)
    return u + p * volume + kinetic(volume, flow)
end
# 온도 T의 2상 내부 에너지: 과냉 액체는 [u_min, u_sat,l], 과열 증기는 [u_sat,v, u_max]에서 푼다.
function steam_energy(T, p, liquid)
    liquid_energy, vapor_energy = NuriNetwork.two_phase_saturation_energies(STEAM, p)
    lower, upper = liquid ? (STEAM.minimum_internal_energy_J_kg, liquid_energy) :
        (vapor_energy, STEAM.maximum_internal_energy_J_kg)
    return bisect(u -> steam_temperature(u, p) - T, lower, upper)
end

# 왼쪽 절점의 전엔탈피 [J/kg] (2P는 내부 에너지 u, 기체는 온도 T로 상태를 준다).
left_total(name, state, p, flow) = name == "I4" ? gas_total(state, p, flow) : steam_total(state, p, flow)

# 왼쪽 저장조 포트 대류의 역류 문턱 유량 [kg/s] (|ṁ|의 매끈한 꼴 M = √(ṁ² + 문턱²)).
# 2P: 문턱² = 4 q_rev S²/(2 v(ũ = 0.5, p)). 기체: 문턱 = Mach_rev ρ(T, p) a(T) S (절점 상태).
function left_reversal_flow(name, temperature, p)
    if name == "I4"
        density = NuriNetwork.gas_density(GAS, temperature, p)
        return GAS.reversal_mach * density * NuriNetwork.gas_sound_speed(GAS, temperature) * AREA_M2
    end
    mixture_volume = NuriNetwork.two_phase_specific_volume(STEAM, 0.5, p)
    return sqrt(4 * STEAM.reversal_pressure_Pa * AREA_M2^2 / (2 * mixture_volume))
end

# 오른쪽 절점의 전엔탈피 [J/kg] (인터페이스 쪽 꼴, 운동 항 포함).
function right_total(name, temperature, p, flow, humidity)
    if name == "I2"
        return liquid_enthalpy(temperature, p) + kinetic(1 / liquid_density(temperature, p), flow)
    end
    if name == "I3"
        return gas_total(temperature, p, flow)
    end
    return air_total(temperature, p, humidity, flow)
end

# 온도 탐색 구간 [K].
const TEMPERATURE_BRACKETS = (I2=(280.0, 370.0), I3=(400.0, 480.0), I4=(250.0, 400.0), I5=(390.0, 470.0))

"""
    fluid_interfaces_reference_outputs(name, right_Pa)

오른쪽 저장조 압력 right_Pa에서 모델 name의 출력이다.
- 유량: 모든 압력 강하가 오른쪽 저항에 걸린다 (인터페이스 p_l = p_r, 센서 이상적). ṁ = g(p_L − right_Pa).
- 왼쪽 저장조 포트 대류: Φ = (M + ṁ)/2 ht_L − (M − ṁ)/2 ht_l (ht_L은 저장조 상태, ht_l은 절점 상태).
  2P와 기체의 문턱 유량은 커서 작은 유량에서 이 섞임을 기준해에 넣는다.
- 인터페이스: T_l = T_r = T, Φ_r = −Φ + ṁ (ht_l − ht_r). 오른쪽 절점 에너지 보존: −Φ_r = ṁ ht_t.
  ht_t는 정방향이면 ht_r(T) (저항으로 들어감), 역방향이면 오른쪽 저장조에서 저항을 지나온 값이다
  (오른쪽 분야의 포트 대류 문턱은 작아서 무시한다. 열액체 저항은 h = u + p/ρ를 나른다).
  이 식을 T에 대해 이분법으로 푼다. 2P 왼쪽 절점의 u는 T(u, p) = T로 푼다 (과냉 액체 또는 과열 증기).
- I1은 열액체 포트 대류만 있다: 정방향 Φ = ṁ h(T_L), 역방향 Φ = ṁ h(T_I) (운동 항 없음).
- 습공기 수증기 유량 (r → r2): 정방향 ṁ x_w,I(p, T), 역방향 ṁ x_w,R.
"""
function fluid_interfaces_reference_outputs(name, right_Pa)
    condition = getproperty(CONDITIONS, Symbol(name))
    pressure = condition.left_Pa
    flow = resistance_flow(pressure - right_Pa)
    if name == "I1"
        temperature = flow >= 0 ? condition.left_K : INTERFACE_TEMPERATURE_K
        return [flow, flow * liquid_enthalpy(temperature, pressure), pressure, temperature]
    end
    liquid_left = name == "I2"
    gas_left = name == "I4"
    # 왼쪽 절점 상태: 기체는 온도, 2P는 그 온도의 내부 에너지다.
    left_state = gas_left ? (T -> T) : (T -> steam_energy(T, pressure, liquid_left))
    reservoir_total = left_total(name, left_state(condition.left_K), pressure, flow)
    right_humidity = RIGHT_HUMIDITY
    if flow >= 0
        if name == "I4"
            right_humidity = NuriNetwork.moist_air_specific_humidity(AIR, pressure, condition.left_K,
                :relative_humidity, 0.5)
        elseif name == "I5"
            right_humidity = 0.02
        end
    end
    if name == "I2"
        chain_total = liquid_enthalpy(condition.right_K, right_Pa)
    elseif name == "I3"
        chain_total = gas_total(condition.right_K, right_Pa, flow)
    else
        chain_total = air_total(condition.right_K, right_Pa, RIGHT_HUMIDITY, flow)
    end
    function energy_flow(T)
        magnitude = sqrt(flow^2 + left_reversal_flow(name, T, pressure)^2)
        node_total = left_total(name, left_state(T), pressure, flow)
        return (magnitude + flow) / 2 * reservoir_total - (magnitude - flow) / 2 * node_total
    end
    function energy_balance(T)
        node_total = left_total(name, left_state(T), pressure, flow)
        right_node_total = right_total(name, T, pressure, flow, right_humidity)
        target = flow >= 0 ? right_node_total : chain_total
        return energy_flow(T) - flow * (node_total - right_node_total) - flow * target
    end
    lower, upper = getproperty(TEMPERATURE_BRACKETS, Symbol(name))
    temperature = bisect(energy_balance, lower, upper)
    outputs = [flow, energy_flow(temperature), pressure, temperature]
    if name in ("I4", "I5")
        if flow >= 0 && name == "I4"
            # 계면 습도는 계면 온도에서 다시 계산한다.
            right_humidity = NuriNetwork.moist_air_specific_humidity(AIR, pressure, temperature, :relative_humidity, 0.5)
        end
        push!(outputs, flow * right_humidity)
    end
    return outputs
end

"""
    fluid_interfaces_reference(name)

I1–I5의 독립 기준해다. 상태가 없는 회로라 시각마다 `fluid_interfaces_reference_outputs`를 푼다.
"""
function fluid_interfaces_reference(name)
    condition = getproperty(CONDITIONS, Symbol(name))
    bias, amplitude, frequency_Hz = PRESSURE_WAVE
    times_s = collect(range(0.0, FLUID_INTERFACES_END_S; length=FLUID_INTERFACES_STEPS + 1))
    columns = [fluid_interfaces_reference_outputs(name,
        condition.left_Pa + bias + amplitude * sin(2π * frequency_Hz * t)) for t in times_s]
    return (times_s=times_s, outputs=reduce(hcat, columns))
end

"""
    fluid_interfaces_simscape(name)

Simscape 기록 `benchmarks/data/simscape_lib_fluid_systems_fluid_interfaces_<name>.csv`가 있으면 읽고, 없으면 nothing이다.
"""
function fluid_interfaces_simscape(name)
    path = joinpath(dirname(@__DIR__), "data", "simscape_lib_fluid_systems_fluid_interfaces_$name.csv")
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
    fluid_interfaces_relative_error(outputs, reference)

행마다 최대 절대 오차를 그 행 기준값의 최대 크기로 나눈 값 가운데 최댓값이다.
온도 행 (4)은 273.15 K를, 압력 행 (3)은 행의 평균을 뺀 값으로 잰다 (일정한 압력이면 1 Pa로 나눈다).
"""
function fluid_interfaces_relative_error(outputs, reference)
    worst = 0.0
    for row in axes(reference, 1)
        if row == 3
            scale = 1.0
        else
            offset = row == 4 ? 273.15 : 0.0
            scale = maximum(x -> abs(x - offset), reference[row, :])
        end
        worst = max(worst, maximum(abs, outputs[row, :] .- reference[row, :]) / scale)
    end
    return worst
end

end
