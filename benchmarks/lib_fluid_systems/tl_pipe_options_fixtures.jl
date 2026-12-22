# 작업 501j Fluids Pipe (TL)의 선택지 (공칭·표 마찰, 손실 계수, 높이 차) 시험 모델 J1, J2, J3과 준정상 기준해다.
# 회로: 저장조 (3e5 Pa, 320 K) → 관 (열 포트는 아무 데도 잇지 않아 단열) → 유량 센서 → 입력 압력 저장조 (320 K).
# 물 (059b 표, 섞인 공기 없음)은 압축성이 작고 (관 용량 ρV/β ~ 5e-10 kg/Pa) 관성이 없어 유량은 출구 압력을 거의 바로 따른다.
# 섞인 공기 0.5% (059b 기본)는 용량을 키워 유량이 1e-2 늦게 따라가므로 이 모델은 공기 0을 쓴다.
# 기준해는 매 시각 정상 운동량 식을 이분법으로 푼다 (블록 코드를 쓰지 않는다). 온도는 320 K로 둔다.
# 높이에 따른 온도 변화 g Δz/c_p ~ 7e-3 K와 압축성 지연 (ρV/β ṗ ~ 1e-6 kg/s)이 기준해 오차 (약 1e-5)를 정한다.
module TLPipeOptionsFixtures

using NuriNetwork
using NuriSystem: BlockSystem, SineWave, add_block!, connect!

include(joinpath(dirname(@__DIR__), "thermal_liquid_pipe_fixtures.jl"))
using .ThermalLiquidPipeFixtures: read_csv_numbers, thermal_liquid_water_table_keywords

# 물 표 물성, 섞인 공기 없음.
water_keywords() = merge(thermal_liquid_water_table_keywords(), (air_fraction=0.0,))

export TL_PIPE_OPTIONS_MODELS, TL_PIPE_OPTIONS_STEPS, TL_PIPE_OPTIONS_END_S, TL_PIPE_OPTIONS_REFERENCE_LIMITS,
    TL_PIPE_OPTIONS, build_tl_pipe_options_system, tl_pipe_options_reference, tl_pipe_options_simscape,
    tl_pipe_options_relative_error

const TL_PIPE_OPTIONS_MODELS = ("J1", "J2", "J3")
const TL_PIPE_OPTIONS_STEPS = 100
const TL_PIPE_OPTIONS_END_S = 1.0
const TEMPERATURE_K = 320.0
const INLET_PA = 3e5
# 출구 압력 u(t) = A sin(2πνt) + b [Pa]. 3.5e5 Pa까지 올라 역류가 생긴다.
const OUTLET_PRESSURE = (1.5e5, 2e5, 1.0)
# 공통 단면 (사용자 지정 S 1e-4 m², D_h 0.0113 m), 길이 10 m, 시작 2.5e5 Pa, 320 K.
const SECTION = (geometry=:custom, length_m=10.0, area_m2=1e-4, hydraulic_diameter_m=0.0113, roughness_m=5e-5,
    initial_pressure_Pa=2.5e5, initial_temperature_K=TEMPERATURE_K)
const TL_PIPE_OPTIONS = (
    J1=(segments=2, elevation_gain_m=3.0, friction=:nominal, nominal_mass_flow_kg_s=[0.05, 0.2],
        nominal_pressure_drop_Pa=[5e3, 6e4]),
    J2=(segments=3, elevation_gain_m=-2.0, friction=:haaland, local_resistance=:loss_coefficient,
        loss_coefficient=1.5),
    J3=(segments=2, elevation_gain_m=1.0, friction=:tabulated),
)

# 열은 DOPRI5, BDF, NDF 순이다. 각 열은 rtol 1e-6, 1e-8, 1e-10의 한계다.
# 준정상 기준해는 체적실 압축성 (ρV/β ṗ ≈ 1e-3 ṁ)을 빼므로 오차가 3e-4 아래로 내려가지 않는다.
# 한계는 측정 최댓값 (J1 3.3e-4, J2 3.0e-4, J3 2.5e-4)의 4배를 유효 숫자 하나로 올린 값이다.
const TL_PIPE_OPTIONS_REFERENCE_LIMITS = (
    J1=((2e-3, 2e-3, 2e-3), (2e-3, 2e-3, 2e-3), (2e-3, 2e-3, 2e-3)),
    J2=((2e-3, 2e-3, 2e-3), (2e-3, 2e-3, 2e-3), (2e-3, 2e-3, 2e-3)),
    J3=((1e-3, 1e-3, 1e-3), (1e-3, 1e-3, 1e-3), (1e-3, 1e-3, 1e-3)))

"""
    build_tl_pipe_options_network(name)

저장조 n0 (3e5 Pa, 320 K, 포트 1e-4 m²) → 관 `pipe` (선택지 `TL_PIPE_OPTIONS`, 열 포트 h 단열) → n1 → 유량 센서 → n2
→ 입력 압력 저장조 (320 K, 1e-4 m²). 첫 안쪽 마디 pipe/s1에 압력 센서. 출력: ṁ, p_s1.
"""
function build_tl_pipe_options_network(name)
    options = getproperty(TL_PIPE_OPTIONS, Symbol(name))
    network = PhysicalNetwork()
    add_component!(network, "settings", ThermalLiquidSettingsTL(; water_keywords()...), "n0")
    inlet = ReservoirTL(; pressure_spec=:specified, reservoir_pressure_Pa=INLET_PA, reservoir_temperature_K=TEMPERATURE_K,
        area_m2=1e-4)
    add_component!(network, "inlet", inlet, "n0")
    add_component!(network, "pipe", FluidsPipeTL(; SECTION..., options...), "n0", "n1", "h")
    add_component!(network, "flow_sensor", FlowRateSensorTL(; energy_flow=false), "n1", "n2")
    outlet = ReservoirTL(; pressure_input=true, reservoir_temperature_K=TEMPERATURE_K, area_m2=1e-4)
    add_component!(network, "outlet", outlet, "n2")
    add_component!(network, "sensor", PressureTemperatureSensorTL(), "pipe/s1")
    return network
end

function build_tl_pipe_options_system(name)
    amplitude, bias, frequency_Hz = OUTLET_PRESSURE
    system = BlockSystem()
    add_block!(system, "u1", SineWave(; amplitude, bias, frequency_Hz, phase_rad=0.0))
    add_block!(system, "net", NetworkBlock(build_tl_pipe_options_network(name)))
    connect!(system, ("u1", 1), ("net", 1))
    return system
end

# ---------------------------------------------------------------------------
# 준정상 기준해
# ---------------------------------------------------------------------------

const GRAVITY = 9.81
const WATER = NuriNetwork.domain_parameter_source(ThermalLiquidSettingsTL(; water_keywords()...))

density(p) = NuriNetwork.tl_density(WATER, TEMPERATURE_K, p).value
viscosity(p) = NuriNetwork.tl_dynamic_viscosity(WATER, TEMPERATURE_K, p).value
sine(parameters, t) = parameters[1] * sin(2π * parameters[3] * t) + parameters[2]

const DEFAULT_REYNOLDS = [400, 1000, 1500, 3000, 4000, 6000, 10000, 20000, 40000, 60000, 100000, 1e8]
const DEFAULT_FRICTION = [0.264, 0.112, 0.071, 0.0417, 0.0387, 0.0268, 0.025, 0.0232, 0.0226, 0.022, 0.0214, 0.0214]

function table_friction(reynolds)
    if reynolds <= DEFAULT_REYNOLDS[1]
        return DEFAULT_FRICTION[1]
    end
    if reynolds >= DEFAULT_REYNOLDS[end]
        return DEFAULT_FRICTION[end]
    end
    k = findlast(value -> value <= reynolds, DEFAULT_REYNOLDS)
    fraction = (reynolds - DEFAULT_REYNOLDS[k]) / (DEFAULT_REYNOLDS[k + 1] - DEFAULT_REYNOLDS[k])
    return DEFAULT_FRICTION[k] + (DEFAULT_FRICTION[k + 1] - DEFAULT_FRICTION[k]) * fraction
end

"""
    half_loss(options, flow, p)

반 분할 손실 δ [Pa]. Haaland·표: 층류 μ 64 L_h ṁ/(2ρD²S), 난류 (f L_h/D + C_h) ṁ|ṁ|/(2ρS²), Re 2000–4000은 3차 이음.
등가 길이 (추가 길이 1 m 기본) L_h = (L + 1)/(2N), 손실 계수 L_h = L/(2N), C_h = C/(2N), 표 L_h = L/(2N).
공칭: δ = K_p/(2N) ṁ √(ṁ² + 1e-12), K_p = Σ Δp ṁ²/Σ ṁ⁴.
"""
function half_loss(options, flow, p)
    N = options.segments
    if options.friction === :nominal
        flows = options.nominal_mass_flow_kg_s
        K = sum(options.nominal_pressure_drop_Pa .* flows .^ 2) / sum(flows .^ 4)
        return K / (2N) * flow * sqrt(flow^2 + 1e-12)
    end
    L = SECTION.length_m
    D = SECTION.hydraulic_diameter_m
    S = SECTION.area_m2
    if options.friction === :tabulated
        L_h = L / (2N)
        C_h = 0.0
    elseif get(options, :local_resistance, :equivalent_length) === :loss_coefficient
        L_h = L / (2N)
        C_h = options.loss_coefficient / (2N)
    else
        L_h = (L + 1.0) / (2N)
        C_h = 0.0
    end
    ρ = density(p)
    μ = viscosity(p)
    laminar = μ * 64 * L_h / (2 * ρ * D^2 * S) * flow
    Re = abs(flow) * D / (S * μ)
    if Re <= 2000
        return laminar
    end
    if options.friction === :haaland
        f = 1 / (-1.8 * log10(6.9 / Re + (SECTION.roughness_m / D / 3.7)^1.11))^2
    else
        f = table_friction(Re)
    end
    turbulent = (f * L_h / D + C_h) * flow * abs(flow) / (2 * ρ * S^2)
    if Re >= 4000
        return turbulent
    end
    u = (Re - 2000) / 2000
    w = 3u^2 - 2u^3
    return (1 - w) * laminar + w * turbulent
end

function bisect(f, lower, upper)
    f_lower = f(lower)
    for _ in 1:200
        middle = (lower + upper) / 2
        f_middle = f(middle)
        if (f_middle > 0) == (f_lower > 0)
            lower, f_lower = middle, f_middle
        else
            upper = middle
        end
        if upper - lower <= 1e-15 * max(1.0, abs(lower))
            break
        end
    end
    return (lower + upper) / 2
end

"""
    march(options, flow)

유량 ṁ (A → B)으로 분할을 따라간다. 분할마다 p_A − p_i = δ(ṁ, ρ_i) + ρ_i g δz (p_i는 고정점 반복),
p_B = p_i − δ(ṁ, ρ_i) − ρ_i g δz, δz = Δz/(2N). 출구 압력과 첫 분할 B 쪽 압력 (pipe/s1)을 반환한다.
"""
function march(options, flow)
    δz = options.elevation_gain_m / (2 * options.segments)
    p_left = INLET_PA
    first_boundary = NaN
    for i in 1:options.segments
        p_i = p_left
        for _ in 1:50
            p_i = p_left - half_loss(options, flow, p_i) - density(p_i) * GRAVITY * δz
        end
        p_left = p_i - half_loss(options, flow, p_i) - density(p_i) * GRAVITY * δz
        if i == 1
            first_boundary = p_left
        end
    end
    return p_left, first_boundary
end

function quasi_steady(options, outlet_Pa)
    flow = bisect(flow -> first(march(options, flow)) - outlet_Pa, -2.0, 2.0)
    return [flow, last(march(options, flow))]
end

"""
    tl_pipe_options_reference(name)

매 출력 시각의 준정상 해 (ṁ, p_s1)다.
"""
function tl_pipe_options_reference(name)
    options = getproperty(TL_PIPE_OPTIONS, Symbol(name))
    times_s = collect(range(0.0, TL_PIPE_OPTIONS_END_S; length=TL_PIPE_OPTIONS_STEPS + 1))
    columns = [quasi_steady(options, sine(OUTLET_PRESSURE, t)) for t in times_s]
    return (times_s=times_s, outputs=reduce(hcat, columns))
end

"""
    tl_pipe_options_simscape(name)

Simscape 기록 `benchmarks/data/simscape_lib_fluid_systems_tl_pipe_options_<name>.csv`가 있으면 읽고, 없으면 nothing이다.
"""
function tl_pipe_options_simscape(name)
    path = joinpath(dirname(@__DIR__), "data", "simscape_lib_fluid_systems_tl_pipe_options_$name.csv")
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
    tl_pipe_options_relative_error(outputs, reference)

출력마다 max |y − y_ref| / max(max |y_ref|, 1e-12)의 최댓값이다. first_column부터 비교한다.
준정상 기준해와 비교할 때는 2 (t = 0의 시작 압력 과도를 뺀다), Simscape와 비교할 때는 1이다.
"""
function tl_pipe_options_relative_error(outputs, reference; first_column=1)
    worst = 0.0
    columns = first_column:size(reference, 2)
    for row in axes(reference, 1)
        scale = max(maximum(abs, reference[row, columns]), 1e-12)
        worst = max(worst, maximum(abs, outputs[row, columns] .- reference[row, columns]) / scale)
    end
    return worst
end

end
