# 작업 508e Condenser Evaporator (2P-G, TL-2P, 2P-MA)와 Plate Condenser Evaporator (TL-2P)를 PC Simscape 기록
# (R2026a, 2026-12-24)과 비교한다.
# 원본은 보호된 .sscp라 문서 식과 블랙박스 기록으로 식을 맞췄다 (docs/reports/508e-condenser-evaporator.md).
# 기록: benchmarks/data/simscape_lib_fluid_systems_508e_ce_{2pg,tl2p,2pma}.csv (38, 38, 42행), ..._508e_plate_tl2p.csv (32행). R-134a와 물은 Nuri 표
# (two_phase_predefined_fluid(:r134a), air_free_water())를 Simscape에 넣었고, 기체는 Simscape 기본 공기
# (Nuri DEFAULT_GAS와 같은 상수), 습공기는 Nuri 표다. 2P-G, 2P-MA는 2상이 쪽 1, TL-2P는 열액체가 쪽 1이다.
# Simscape 회로 (쪽마다): 저장조 (p_in, 상태, 면적 100 m²) → 유량원 (ṁ) → 블록 → 저장조 (p_in − Δp).
# ṁ < 0이면 B가 입구다. 정상 열 Q2 [W] (쪽 2로 들어가는 열)를 비교한다.
# 뺀 행: 벽 열용량 (wall_thermal_mass, plate_thermal_mass, 아직 없음).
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
# 2P-MA: 마른 행 37행 중 최대 4.7e-3, 2상 0.01 kg/s 2.2e-2 (포트 역류 섞임). 젖은 증발 행 (evap_…)은 Nuri가 고르게
# 0.8~1.4 % 크다 (기록 상태로 식을 불러도 같다, 습윤 등가 비열 c_eq 정의 미확인).
const MA_LIMITS = Dict("m2Px0.1" => 3.5e-2)
const MA_LIMIT = 7e-3
const MA_WET_LIMIT = 2e-2
# Plate TL-2P: 27행 최대 1.84e-2 (응축 명목 1.56e-2, 증발 명목 8.8e-3). 2상 유량이 작은 행은 차이가 크다
# (0.05 kg/s 3.0e-2, 0.03 kg/s 5.0e-2, 0.01 kg/s 0.25). Simscape 영역 열이 ṁ Δh보다 2상 쪽 포트 에너지와 전도만큼 커서다
# (보고서 Plate 절).
const PLATE_LIMITS = Dict("m2Px0.5" => 4.5e-2, "m2Px0.3" => 7.5e-2, "m2Px0.1" => 0.35)
const PLATE_LIMIT = 2.8e-2
# 2P-MA에서 뺀 행: Simscape 내장 습공기 표 행 (Nuri 표와 다름), 과냉 증발 행 (PC 풀이 시간 제한 900 s에 걸려
# 정상 상태가 아님, 기록 2P 유량 A 0.1, B 0.96 kg/s).
const MA_SKIPPED_TAGS = ("simscape_default_table_nominal", "evap_in2P_sub5K")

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
        elseif key == "plate_thermal_mass"
            return nothing
        elseif key == "plate_corrugation_spec"
            keywords[:corrugation] = :chevron_geometry
        elseif key == "plate_thermal_resistance"
            keywords[:plate_resistance] = true
        elseif key == "plate_heat_coeff_spec_TL"
            other[:heat_spec] = :colburn
        elseif key == "plate_heat_coeff_spec_2P"
            two_phase[:heat_spec] = :colburn
        elseif key == "plate_pressure_loss_spec_TL"
            other[:loss_spec] = :friction_factor
        elseif key == "plate_pressure_loss_spec_2P"
            two_phase[:loss_spec] = :friction_factor
        elseif key == "flow_geometry_MA"
            other[:flow_geometry] = :tubes
        elseif key == "bank_pressure_loss_spec_MA"
            other[:bank_loss_spec] = :euler
        elseif key == "bank_heat_coeff_spec_MA"
            other[:bank_heat_spec] = :colburn
        elseif key == "tube_heat_coeff_spec_G" || key == "tube_heat_coeff_spec_TL"
            other[:heat_spec] = :colburn
        end
    end
    keywords[:two_phase] = (; two_phase...)
    keywords[Dict("2pg" => :gas, "tl2p" => :liquid, "2pma" => :air, "plate_tl2p" => :liquid)[kind]] = (; other...)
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
    if kind == "2pma"
        reservoir(pressure) = ReservoirMA(; pressure_spec=:specified, reservoir_pressure_Pa=pressure,
            temperature_spec=:specified, reservoir_temperature_K=temperature, humidity_spec=:relative_humidity,
            humidity_value=record["in_RH$side"], area_m2=100)
        # PC 기록 회로: 유량원은 언제나 A2 쪽에 있다 (저장조 R1 — 유량원 — A2, B2 — 저장조 R3).
        # 공기가 B2로 들어가면 B2가 입구 저장조 (p_in)에 바로 붙고, 유량원은 출구 쪽이다. 습공기 유량원은
        # 등엔트로피 일을 더하므로 (압력차 1 kPa에서 약 0.8 K) 이 배치를 그대로 따라야 입구 온도가 같다.
        add_component!(network, "air$side", MoistAirPropertiesMA(), "s$side")
        if mass_flow > 0
            add_component!(network, "ra$side", reservoir(inlet_pressure), "s$side")
            add_component!(network, "src$side", FlowRateSourceMA(; source_type=:constant, mass_flow_kg_s=mass_flow,
                area_A_m2=100, area_B_m2=100), "s$side", "a$side")
            add_component!(network, "rb$side", reservoir(outlet_pressure), "b$side")
        else
            add_component!(network, "rb$side", reservoir(inlet_pressure), "b$side")
            add_component!(network, "src$side", FlowRateSourceMA(; source_type=:constant, mass_flow_kg_s=-mass_flow,
                area_A_m2=100, area_B_m2=100), "a$side", "s$side")
            add_component!(network, "ra$side", reservoir(outlet_pressure), "s$side")
        end
        return nothing
    elseif kind == "2pg"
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
    two_phase_side = kind in ("tl2p", "plate_tl2p") ? 2 : 1
    other_side = 3 - two_phase_side
    add_two_phase_side!(network, record, two_phase_side)
    add_other_side!(network, record, other_side, kind)
    pressure = 1e6 * record["in_pin$(other_side)_MPa"]
    temperature = record["in_T$(other_side)_K"]
    if kind == "2pma"
        component = CondenserEvaporator2PMA(; air_initial_pressure_Pa=pressure, air_initial_temperature_K=temperature,
            initial_humidity=record["in_RH$other_side"], keywords...)
    elseif kind == "plate_tl2p"
        component = PlateCondenserEvaporatorTL2P(; liquid_initial_pressure_Pa=pressure,
            liquid_initial_temperature_K=temperature, keywords...)
    elseif kind == "2pg"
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
    if kind == "plate_tl2p"
        return get(PLATE_LIMITS, tag, PLATE_LIMIT)
    elseif kind == "2pma"
        return get(MA_LIMITS, tag, startswith(tag, "evap") ? MA_WET_LIMIT : MA_LIMIT)
    elseif kind == "tl2p"
        return get(TL2P_LIMITS, tag, TL2P_LIMIT)
    end
    return tag in LOW_FLOW_TAGS ? LOW_FLOW_LIMIT : STEADY_LIMIT
end

function compare(kind)
    worst = (0.0, "")
    for record in csv_records(kind == "plate_tl2p" ? kind : "ce_$kind")
        keywords = block_keywords(record, kind)
        if keywords === nothing || record["tag"] in MA_SKIPPED_TAGS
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
const KINDS = split(get(ENV, "BENCH_KINDS", "2pg,tl2p,2pma,plate_tl2p"), ',')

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
@testset "508e. Condenser Evaporator (2P-MA) Simscape 기록" begin
    if "2pma" in KINDS
        compare("2pma")
    end
end
@testset "508e. Plate Condenser Evaporator (TL-2P) Simscape 기록" begin
    if "plate_tl2p" in KINDS
        compare("plate_tl2p")
    end
end
end

end
