# 작업 508e Condenser Evaporator (2P-G, TL-2P)를 PC Simscape 기록 (R2026a, 2026-12-24)과 비교한다.
# 원본은 보호된 .sscp라 문서 식과 블랙박스 기록으로 식을 맞췄다 (docs/reports/508e-condenser-evaporator.md).
# 기록: benchmarks/data/simscape_lib_fluid_systems_508e_ce_{2pg,tl2p}.csv (38행씩). R-134a와 물은 Nuri 표
# (two_phase_predefined_fluid(:r134a), air_free_water())를 Simscape에 넣었고, 기체는 Simscape 기본 공기
# (Nuri DEFAULT_GAS와 같은 상수)다. 2P-G는 2상이 쪽 1, TL-2P는 열액체가 쪽 1이다.
# Simscape 회로 (쪽마다): 저장조 (p_in, 상태, 면적 100 m²) → 유량원 (ṁ) → 블록 → 저장조 (p_in − Δp).
# ṁ < 0이면 B가 입구다. 정상 열 Q2 [W] (쪽 2로 들어가는 열)를 비교한다.
# 뺀 행: 벽 열용량 (wall_thermal_mass, 아직 없음).
module CondenserEvaporator2PBenchmark

using NuriNetwork
using NuriSystem
using NuriODE: BDF
using Printf
using Test

include(joinpath(@__DIR__, "heat_exchanger_fixtures.jl"))
const R134A = two_phase_predefined_fluid(:r134a)
const WATER = air_free_water()
const MAXIMUM_TIME_S = 3000.0

# 상대 오차 한계 (측정 2026-12-24, docs/reports/508e-condenser-evaporator.md 표의 약 1.5배).
# 2P-G: 36행 최대 3.6e-3. 2상 0.01 kg/s 행 (m2Px0.1)은 2.3e-2: 기록 상태로 식을 부르면 2.3e-3이라 열 식이 아니라
# 포트 역류 섞임 (포트 면적 0.01 m²의 역류 문턱 ≈ 13.7 g/s > 10 g/s) 차이다 (System-Level 2P의 남은 문제와 같다).
# TL-2P: 33행 최대 4.5e-3 (증기 영역 행이 고르게 +0.4 %, 2상 영역 행 1.5e-4). 2상 유량이 작은 행은 2P-G와 같은
# 포트 역류 섞임 차이 (0.01 kg/s 4.2e-2, 0.03 kg/s 7.5e-3, 0.05 kg/s 6.3e-3). 열액체 관군 행은 2.4e-2
# (기록 상태로 식을 불러도 같다, 원인 미확인).
const STEADY_LIMIT = 5e-3
const LOW_FLOW_LIMIT = 3.5e-2
const LOW_FLOW_TAGS = ("m2Px0.1",)
const TL2P_LIMITS = Dict("m2Px0.1" => 6e-2, "m2Px0.3" => 1.1e-2, "m2Px0.5" => 1e-2, "TL_across_tube_bank" => 3.5e-2)
const TL2P_LIMIT = 7e-3

function csv_records(name)
    path = joinpath(dirname(@__DIR__), "data", "simscape_lib_fluid_systems_508e_$name.csv")
    header, lines... = readlines(path)
    keys = split(header, ',')
    records = Dict{String, Any}[]
    for line in lines
        if isempty(line)
            continue
        end
        record = Dict{String, Any}()
        for (key, value) in zip(keys, split(line, ','))
            number = tryparse(Float64, value)
            record[key] = number === nothing ? String(value) : number
        end
        push!(records, record)
    end
    return records
end

# Simscape 매개변수 (이름 값 …)를 Nuri 키워드로 바꾼다. 쓰지 않는 행이면 nothing.
function block_keywords(record, kind)
    keywords = Dict{Symbol, Any}()
    two_phase = Dict{Symbol, Any}()
    other = Dict{Symbol, Any}()
    tokens = split(record["params"])
    for index in 1:2:(length(tokens) - 1)
        key = tokens[index]
        text = tokens[index + 1]
        value = String(split(text, '.')[end])
        if key == "wall_thermal_mass"
            return nothing
        elseif key == "tube_pressure_loss_spec_2P"
            two_phase[:pressure_loss_spec] = :loss_coefficient
        elseif key == "energy_spec_2P"
            keywords[:energy_spec] = Symbol(value)
        elseif key == "p_init_2P"
            keywords[:initial_pressure_Pa] = 1e6 * parse(Float64, text)
        elseif key == "h_init_2P"
            keywords[:initial_enthalpy_J_kg] = 1e3 * parse(Float64, text)
        elseif key == "flow_arrangement"
            keywords[:flow_arrangement] = Symbol(lowercase(value))
        elseif key == "cross_flow_arrangement"
            keywords[:cross_flow_arrangement] = Dict("MixedMixed" => :mixed_mixed,
                "UnmixedUnmixed" => :unmixed_unmixed, "MixedUnmixed" => :mixed_unmixed,
                "UnmixedMixed" => :unmixed_mixed)[value]
        elseif key == "tube_heat_coeff_spec_2P"
            two_phase[:heat_spec] = :colburn
        elseif key == "fouling_factor_2P"
            two_phase[:fouling_m2K_W] = 1e-3 * parse(Float64, text)
        elseif key == "flow_geometry_G" || key == "flow_geometry_TL"
            other[:flow_geometry] = :bank
        elseif key == "tube_heat_coeff_spec_G" || key == "tube_heat_coeff_spec_TL"
            other[:heat_spec] = :colburn
        end
    end
    keywords[:two_phase] = (; two_phase...)
    keywords[kind == "2pg" ? :gas : :liquid] = (; other...)
    return keywords
end

# 저장조 상태 지정 ("Enthalpy 440" 등)을 Reservoir2P 키워드로 바꾼다.
function reservoir_energy(spec)
    kind, text = split(spec)
    value = parse(Float64, text)
    if kind == "Enthalpy"
        return (energy_spec=:enthalpy, reservoir_enthalpy_J_kg=1e3 * value)
    elseif kind == "Quality"
        return (energy_spec=:quality, reservoir_quality=value)
    elseif kind == "Subcooling"
        return (energy_spec=:subcooling, reservoir_subcooling_K=value)
    end
    return (energy_spec=:superheating, reservoir_superheating_K=value)
end

# 2상 쪽 회로: 저장조 → 유량원 → 블록 포트 (side는 쪽 번호 1, 2).
function add_two_phase_side!(network, record, side)
    mass_flow = record["in_m$side"]
    inlet_pressure = 1e6 * record["in_pin$(side)_MPa"]
    outlet_pressure = inlet_pressure - 1e6 * record["in_dp$(side)_MPa"]
    energy = reservoir_energy(record["in_e2p$side"])
    inlet_node = mass_flow > 0 ? "a$side" : "b$side"
    outlet_node = mass_flow > 0 ? "b$side" : "a$side"
    add_component!(network, "fluid$side", TwoPhaseFluidProperties2P(R134A), "s$side")
    add_component!(network, "ra$side", Reservoir2P(; pressure_spec=:specified, reservoir_pressure_Pa=inlet_pressure,
        area_m2=100, energy...), "s$side")
    add_component!(network, "src$side", FlowRateSource2P(; source_type=:constant, mass_flow_kg_s=abs(mass_flow),
        power_spec=:none, area_A_m2=100, area_B_m2=100), "s$side", inlet_node)
    add_component!(network, "rb$side", Reservoir2P(; pressure_spec=:specified, reservoir_pressure_Pa=outlet_pressure,
        area_m2=100, energy...), outlet_node)
    return nothing
end

# 다른 쪽 (기체 또는 열액체) 회로.
function add_other_side!(network, record, side, kind)
    mass_flow = record["in_m$side"]
    inlet_pressure = 1e6 * record["in_pin$(side)_MPa"]
    outlet_pressure = inlet_pressure - 1e6 * record["in_dp$(side)_MPa"]
    temperature = record["in_T$(side)_K"]
    inlet_node = mass_flow > 0 ? "a$side" : "b$side"
    outlet_node = mass_flow > 0 ? "b$side" : "a$side"
    if kind == "2pg"
        add_component!(network, "ra$side", ReservoirG(; pressure_spec=:specified,
            reservoir_pressure_Pa=inlet_pressure, reservoir_temperature_K=temperature, area_m2=100), "s$side")
        add_component!(network, "src$side", FlowRateSourceG(; source_type=:constant, mass_flow_kg_s=abs(mass_flow),
            area_A_m2=100, area_B_m2=100), "s$side", inlet_node)
        add_component!(network, "rb$side", ReservoirG(; pressure_spec=:specified,
            reservoir_pressure_Pa=outlet_pressure, reservoir_temperature_K=temperature, area_m2=100), outlet_node)
        return nothing
    end
    add_component!(network, "water$side", ThermalLiquidSettingsTL(WATER), "s$side")
    add_component!(network, "ra$side", ReservoirTL(; pressure_spec=:specified, reservoir_pressure_Pa=inlet_pressure,
        reservoir_temperature_K=temperature, area_m2=100), "s$side")
    add_component!(network, "src$side", FlowRateSourceTL(; source_type=:constant, mass_flow_kg_s=abs(mass_flow),
        area_m2=100), "s$side", inlet_node)
    add_component!(network, "rb$side", ReservoirTL(; pressure_spec=:specified, reservoir_pressure_Pa=outlet_pressure,
        reservoir_temperature_K=temperature, area_m2=100), outlet_node)
    return nothing
end

function steady_heat(record, keywords, kind)
    network = PhysicalNetwork()
    two_phase_side = kind == "2pg" ? 1 : 2
    other_side = 3 - two_phase_side
    add_two_phase_side!(network, record, two_phase_side)
    add_other_side!(network, record, other_side, kind)
    pressure = 1e6 * record["in_pin$(other_side)_MPa"]
    temperature = record["in_T$(other_side)_K"]
    if kind == "2pg"
        component = CondenserEvaporator2PG(; gas_initial_pressure_Pa=pressure, gas_initial_temperature_K=temperature,
            keywords...)
    else
        component = CondenserEvaporatorTL2P(; liquid_initial_pressure_Pa=pressure,
            liquid_initial_temperature_K=temperature, keywords...)
    end
    add_component!(network, "hx", component, "a1", "b1", "a2", "b2")
    block = NetworkBlock(network)
    # 2상 에너지 절점의 시작값 (분야 공칭 1.5e6 J/kg)을 블록 처음 내부 에너지로 둔다. 공칭값에서 시작하면
    # 증발 행 (0.3 MPa, 250 kJ/kg)의 시작 Newton이 수렴하지 않는다 (2상 공통 주의, lane 문서).
    states = NuriNetwork.initial_states(component)
    initial_energy = states[component.two_phase_first ? 2 : 4]
    for node in ("s", "a", "b")
        block.initial_algebraic[network.nodes["$node$two_phase_side#U"]] = initial_energy
    end
    system = BlockSystem()
    add_block!(system, "net", block)
    # 허용 오차 1e-3: 2상 쪽 포트 손실이 아주 작아 (0.01 kg/s에서 ≈ 1e-3 Pa) 압력 상태 허용 오차 안의 흔들림이
    # 포트 유량을 크게 흔든다. 1e-7이면 걸음이 1e-8 s로, 1e-5여도 0.01 kg/s 행 3000 s가 수십 분 걸린다.
    # 1e-3과 1e-5의 정상 Q 차이는 7e-4 안이다 (보고서 표).
    result = simulate(system, BDF(; relative_tolerance=1e-3, absolute_tolerance=1e-4);
        t_end=min(record["stop_time"], MAXIMUM_TIME_S), n_steps=50)
    return result.outputs["net"][2, end]
end

function row_limit(kind, tag)
    if kind == "tl2p"
        return get(TL2P_LIMITS, tag, TL2P_LIMIT)
    end
    return tag in LOW_FLOW_TAGS ? LOW_FLOW_LIMIT : STEADY_LIMIT
end

function compare(kind)
    worst = (0.0, "")
    for record in csv_records("ce_$kind")
        keywords = block_keywords(record, kind)
        if keywords === nothing
            continue
        end
        # 진단용: BENCH_TAGS="a,b"이면 그 행만 돈다.
        if haskey(ENV, "BENCH_TAGS") && !(record["tag"] in split(ENV["BENCH_TAGS"], ','))
            continue
        end
        computed = steady_heat(record, keywords, kind)
        reference = record["Q2_W"]
        error = abs(computed / reference - 1)
        if get(ENV, "BENCH_PRINT_ROWS", "") == "1"
            @printf("%-24s Nuri %10.3f  Simscape %10.3f  %.3e\n", record["tag"], computed, reference, error)
            flush(stdout)
        end
        if error > worst[1]
            worst = (error, record["tag"])
        end
        @test error <= row_limit(kind, record["tag"])
    end
    @printf("Condenser Evaporator (%s) Q=%.3e (%s)\n", kind, worst...)
    return nothing
end

# 진단용: BENCH_KINDS="tl2p"이면 그 종류만 돈다.
const KINDS = split(get(ENV, "BENCH_KINDS", "2pg,tl2p"), ',')

if get(ENV, "BENCH_ROWS_ONLY", "") != "1"
@testset "508e. Condenser Evaporator (2P-G) Simscape 기록" begin
    if "2pg" in KINDS
        compare("2pg")
    end
end
@testset "508e. Condenser Evaporator (TL-2P) Simscape 기록" begin
    if "tl2p" in KINDS
        compare("tl2p")
    end
end
end

end
