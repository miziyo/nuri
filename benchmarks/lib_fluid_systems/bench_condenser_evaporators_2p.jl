# 작업 508e Condenser Evaporator (2P-G)를 PC Simscape 기록 (R2026a, 2026-12-24)과 비교한다.
# 원본은 보호된 .sscp라 문서 식과 블랙박스 기록으로 식을 맞췄다 (docs/reports/508e-condenser-evaporator.md).
# 기록: benchmarks/data/simscape_lib_fluid_systems_508e_ce_2pg.csv (38행). R-134a는 Nuri 표
# (two_phase_predefined_fluid(:r134a))를 Simscape에 넣었고, 기체는 Simscape 기본 공기 (Nuri DEFAULT_GAS와 같은 상수)다.
# Simscape 회로 (쪽마다): 저장조 (p_in, 상태, 면적 100 m²) → 유량원 (ṁ) → 블록 → 저장조 (p_in − Δp).
# ṁ < 0이면 B가 입구다. 정상 열 Q2 [W] (기체로 들어가는 열)를 비교한다.
# 뺀 행: 벽 열용량 (wall_thermal_mass, 아직 없음).
module CondenserEvaporator2PBenchmark

using NuriNetwork
using NuriSystem
using NuriODE: BDF
using Printf
using Test

const R134A = two_phase_predefined_fluid(:r134a)
const MAXIMUM_TIME_S = 3000.0

# 상대 오차 한계 (측정 2026-12-24, docs/reports/508e-condenser-evaporator.md 표의 약 1.5배).
# 36행 최대 3.6e-3. 2상 0.01 kg/s 행 (m2Px0.1)은 2.3e-2: 기록 상태로 식을 부르면 2.3e-3이라 열 식이 아니라
# 포트 역류 섞임 (포트 면적 0.01 m²의 역류 문턱 ≈ 13.7 g/s > 10 g/s) 차이다 (System-Level 2P의 남은 문제와 같다).
const STEADY_LIMIT = 5e-3
const LOW_FLOW_LIMIT = 3.5e-2
const LOW_FLOW_TAGS = ("m2Px0.1",)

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
function block_keywords(record)
    keywords = Dict{Symbol, Any}()
    two_phase = Dict{Symbol, Any}()
    gas = Dict{Symbol, Any}()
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
        elseif key == "flow_geometry_G"
            gas[:flow_geometry] = :bank
        elseif key == "tube_heat_coeff_spec_G"
            gas[:heat_spec] = :colburn
        end
    end
    keywords[:two_phase] = (; two_phase...)
    keywords[:gas] = (; gas...)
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

function steady_heat(record, keywords)
    network = PhysicalNetwork()
    # 2상 쪽.
    mass_flow = record["in_m1"]
    inlet_pressure = 1e6 * record["in_pin1_MPa"]
    outlet_pressure = inlet_pressure - 1e6 * record["in_dp1_MPa"]
    energy = reservoir_energy(record["in_e2p1"])
    inlet_node = mass_flow > 0 ? "a1" : "b1"
    outlet_node = mass_flow > 0 ? "b1" : "a1"
    add_component!(network, "fluid1", TwoPhaseFluidProperties2P(R134A), "s1")
    add_component!(network, "ra1", Reservoir2P(; pressure_spec=:specified, reservoir_pressure_Pa=inlet_pressure,
        area_m2=100, energy...), "s1")
    add_component!(network, "src1", FlowRateSource2P(; source_type=:constant, mass_flow_kg_s=abs(mass_flow),
        power_spec=:none, area_A_m2=100, area_B_m2=100), "s1", inlet_node)
    add_component!(network, "rb1", Reservoir2P(; pressure_spec=:specified, reservoir_pressure_Pa=outlet_pressure,
        area_m2=100, energy...), outlet_node)
    # 기체 쪽.
    mass_flow = record["in_m2"]
    inlet_pressure = 1e6 * record["in_pin2_MPa"]
    outlet_pressure = inlet_pressure - 1e6 * record["in_dp2_MPa"]
    temperature = record["in_T2_K"]
    inlet_node = mass_flow > 0 ? "a2" : "b2"
    outlet_node = mass_flow > 0 ? "b2" : "a2"
    add_component!(network, "ra2", ReservoirG(; pressure_spec=:specified, reservoir_pressure_Pa=inlet_pressure,
        reservoir_temperature_K=temperature, area_m2=100), "s2")
    add_component!(network, "src2", FlowRateSourceG(; source_type=:constant, mass_flow_kg_s=abs(mass_flow),
        area_A_m2=100, area_B_m2=100), "s2", inlet_node)
    add_component!(network, "rb2", ReservoirG(; pressure_spec=:specified, reservoir_pressure_Pa=outlet_pressure,
        reservoir_temperature_K=temperature, area_m2=100), outlet_node)
    component = CondenserEvaporator2PG(; gas_initial_pressure_Pa=1e6 * record["in_pin2_MPa"],
        gas_initial_temperature_K=temperature, keywords...)
    add_component!(network, "hx", component, "a1", "b1", "a2", "b2")
    block = NetworkBlock(network)
    # 2상 에너지 절점의 시작값 (분야 공칭 1.5e6 J/kg)을 블록 처음 내부 에너지로 둔다. 공칭값에서 시작하면
    # 증발 행 (0.3 MPa, 250 kJ/kg)의 시작 Newton이 수렴하지 않는다 (2상 공통 주의, lane 문서).
    initial_energy = NuriNetwork.initial_states(component)[2]
    for node in ("s1#U", "a1#U", "b1#U")
        block.initial_algebraic[network.nodes[node]] = initial_energy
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

function compare(limit)
    worst = (0.0, "")
    for record in csv_records("ce_2pg")
        keywords = block_keywords(record)
        if keywords === nothing
            continue
        end
        # 진단용: BENCH_TAGS="a,b"이면 그 행만 돈다.
        if haskey(ENV, "BENCH_TAGS") && !(record["tag"] in split(ENV["BENCH_TAGS"], ','))
            continue
        end
        computed = steady_heat(record, keywords)
        reference = record["Q2_W"]
        error = abs(computed / reference - 1)
        if get(ENV, "BENCH_PRINT_ROWS", "") == "1"
            @printf("%-24s Nuri %10.3f  Simscape %10.3f  %.3e\n", record["tag"], computed, reference, error)
            flush(stdout)
        end
        if error > worst[1]
            worst = (error, record["tag"])
        end
        @test error <= (record["tag"] in LOW_FLOW_TAGS ? LOW_FLOW_LIMIT : limit)
    end
    @printf("Condenser Evaporator (2P-G) Q=%.3e (%s)\n", worst...)
    return nothing
end

if get(ENV, "BENCH_ROWS_ONLY", "") != "1"
@testset "508e. Condenser Evaporator (2P-G) Simscape 기록" begin
    compare(STEADY_LIMIT)
end
end

end
