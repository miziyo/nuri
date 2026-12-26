# 작업 175: 밸브·오리피스 블록을 하나씩 압력원 사이에 놓고 유량을 Simscape 기록과 비교한다.
#
# 사용: julia --project=. benchmarks/compare/simscape_valve_sweep.jl [사례 이름의 앞부분 ...]
# 사례 목록은 valve_sweep_cases.json, 기록은 benchmarks/data/simscape_lib_fluid_valves_sweep_<이름>.csv다
# (benchmarks/matlab/simscape_lib_fluid_valves_sweep.m이 만든다).
#
# 회로: 포트마다 압력원 → 유량 센서 → 블록. 밸브는 대부분 상태가 없어서 기록 시각마다 정적 유량을 비교하는 셈이다.
# 오차는 열마다 최대 차이를 기록의 최댓값 (모든 유량 열이 함께)으로 나눈 값이고, 판정 한계는 1e-5다. 여기서는 적기만 하고,
# 합격 판정은 benchmarks/lib_fluid_valves/bench_valve_sweep.jl이 한다. 2026-12-26부터 PC에서 기록한 사례는 모두 저장소에 있다.
module SimscapeValveSweep

using DelimitedFiles
using NuriNetwork
using NuriODE: BDF
using NuriSystem
using Printf

const REPOSITORY = normpath(joinpath(@__DIR__, "..", ".."))
const LIMIT = 1e-5
const ATMOSPHERE_PA = 101325.0

include("simscape_moist_air_table.jl")
# 습공기 기록은 Simscape 내장 표로 돌렸다. 같은 식인지 보려면 물성이 같아야 하므로 그 표를 쓴다.
const SIMSCAPE_MOIST_AIR = simscape_default_moist_air()

# 필요한 만큼만 읽는 JSON 해석기 (객체, 배열, 문자열, 수, 참·거짓).
function parse_json(text)
    position = Ref(1)
    skip_space() = while isspace(text[position[]]); position[] = nextind(text, position[]); end
    function value()
        skip_space()
        character = text[position[]]
        if character == '{'
            result = Dict{String, Any}()
            position[] += 1
            skip_space()
            while text[position[]] != '}'
                key = value()
                skip_space()
                position[] += 1
                result[key] = value()
                skip_space()
                if text[position[]] == ','
                    position[] += 1
                    skip_space()
                end
            end
            position[] += 1
            return result
        elseif character == '['
            items = Any[]
            position[] += 1
            skip_space()
            while text[position[]] != ']'
                push!(items, value())
                skip_space()
                if text[position[]] == ','
                    position[] += 1
                    skip_space()
                end
            end
            position[] += 1
            return items
        elseif character == '"'
            stop = findnext('"', text, position[] + 1)
            string = text[position[] + 1:prevind(text, stop)]
            position[] = stop + 1
            return String(string)
        end
        found = match(r"[^,\]\}\s]+", text, position[])
        position[] = found.offset + ncodeunits(found.match)
        if found.match == "true" || found.match == "false"
            return found.match == "true"
        end
        return parse(Float64, found.match)
    end
    return value()
end

# 분야마다 (압력원, 유량 센서)를 붙인다. 압력원의 입력은 유압이 계기압, 2P가 대기압과의 차이, 나머지가 절대 압력이다.
function add_pressure_port!(network, domain, port)
    source = "n_$port"
    if domain == "H"
        add_component!(network, "flow_$port", HydraulicFlowRateSensor(), source, "v_$port")
        add_component!(network, "source_$port", HydraulicPressureSource(), "ground", source)
        return 0.0
    elseif domain == "IL"
        add_component!(network, "flow_$port", FlowRateSensorIL(), source, "v_$port")
        add_component!(network, "source_$port", ReservoirIL(; pressure_input=true), source)
    elseif domain == "G"
        add_component!(network, "flow_$port", FlowRateSensorG(; energy_flow=false), source, "v_$port")
        add_component!(network, "source_$port", ReservoirG(; pressure_input=true), source)
    elseif domain == "MA"
        add_component!(network, "flow_$port", FlowRateSensorMA(), source, "v_$port")
        add_component!(network, "source_$port", ReservoirMA(; pressure_input=true), source)
    elseif domain == "TL"
        add_component!(network, "flow_$port", FlowRateSensorTL(; energy_flow=false), source, "v_$port")
        add_component!(network, "source_$port", ReservoirTL(; pressure_input=true), source)
    else
        add_component!(network, "flow_$port", FlowRateSensor2P(; energy_flow=false), source, "v_$port")
        add_component!(network, "reservoir_$port", Reservoir2P(), "r_$port")
        add_component!(network, "source_$port", PressureSource2P(), "r_$port", source)
        return ATMOSPHERE_PA
    end
    return 0.0
end

function case_system(item)
    network = PhysicalNetwork()
    domain = item["domain"]
    waves = Dict(port["port"] => port["wave"] for port in item["pressures"])
    system = BlockSystem()
    input_count = 0
    function add_wave!(wave, offset, scale)
        input_count += 1
        add_block!(system, "u$input_count", SineWave(; amplitude=scale * wave[1], bias=scale * wave[2] - offset,
            frequency_Hz=wave[3], phase_rad=wave[4]))
    end
    for port in item["nuri_ports"]
        offset = add_pressure_port!(network, domain, port)
        add_wave!(waves[port], offset, 1.0)
    end
    if domain == "MA"
        add_component!(network, "fluid", MoistAirPropertiesMA(SIMSCAPE_MOIST_AIR), "n_" * item["nuri_ports"][1])
    elseif domain == "P2"
        add_component!(network, "fluid", TwoPhaseFluidProperties2P(), "n_" * item["nuri_ports"][1])
    end
    valve = Base.invokelatest(Core.eval, @__MODULE__, Meta.parse(item["nuri"]))
    add_component!(network, "valve", valve, ("v_$port" for port in item["nuri_ports"])...)
    for signal in item["signals"]
        # 배율 0은 Nuri 블록에 없는 입력이다.
        if signal["nuri_scale"] == 0
            continue
        end
        add_wave!(signal["wave"], 0.0, signal["nuri_scale"])
    end
    block = NetworkBlock(network)
    if domain == "P2"
        # 체적실이 없는 2상 회로는 절점 에너지의 공칭 시작값 1.5e6 J/kg (2상)에서 t = 0 Newton이 수렴하지 않는다
        # (공통 문제, test/lib_fluid_systems/receiver_accumulator_2p.jl과 같다). 저장조 물 (293.15 K 액체) 근처에서 시작한다.
        for (name, index) in network.nodes
            if endswith(name, "#U")
                block.initial_algebraic[index] = 1e5
            end
        end
    end
    add_block!(system, "net", block)
    for k in 1:input_count
        connect!(system, ("u$k", 1), ("net", k))
    end
    return system
end

# 유압 유량 센서는 출력이 둘 (부피 유량, 질량 유량)이다.
function nuri_outputs(item, values)
    ports = item["nuri_ports"]
    width = item["domain"] == "H" ? 2 : 1
    rows = [width * (findfirst(==(port), ports) - 1) + 1 for port in item["outputs"]]
    for k in eachindex(item["positions"])
        push!(rows, width * length(ports) + k)
    end
    return values[rows, :]
end

record_path(item) = joinpath(REPOSITORY, "benchmarks", "data", "simscape_lib_fluid_valves_sweep_$(item["name"]).csv")
sweep_cases() = parse_json(read(joinpath(@__DIR__, "valve_sweep_cases.json"), String))

function compare_case(item)
    data = Float64.(readdlm(record_path(item), ','; skipstart=1))
    steps = size(data, 1) - 1
    system = case_system(item)
    method = BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-13, maximum_step_s=data[end, 1] / 2000)
    simulate(system, method; t_end=data[end, 1], n_steps=steps)
    seconds = @elapsed result = simulate(system, method; t_end=data[end, 1], n_steps=steps)
    outputs = nuri_outputs(item, result.outputs["net"])
    flow_count = length(item["outputs"])
    flow_scale = maximum(abs, data[:, 2:flow_count + 1])
    errors = Float64[]
    for k in axes(outputs, 1)
        scale = k <= flow_count ? flow_scale : maximum(abs, data[:, k + 1])
        push!(errors, maximum(abs, outputs[k, :] .- data[:, k + 1]) / max(scale, 1e-30))
    end
    return (; errors, outputs, data, seconds)
end

function run(prefixes)
    items = sweep_cases()
    if !isempty(prefixes)
        filter!(item -> any(prefix -> startswith(item["name"], prefix), prefixes), items)
    end
    for item in items
        if !isfile(record_path(item))
            println(rpad(item["name"], 25), "기록 없음")
            continue
        end
        try
            result = compare_case(item)
            worst = argmax(result.errors)
            k = argmax(abs.(result.outputs[worst, :] .- result.data[:, worst + 1]))
            verdict = maximum(result.errors) <= LIMIT ? "pass" : "DIFF"
            @printf("%-24s %s %.2e t=%.4f 열 %d @%.4f (%.7g / %.7g) %s\n", item["name"], verdict, maximum(result.errors),
                result.seconds, worst, result.data[k, 1], result.outputs[worst, k], result.data[k, worst + 1],
                join([@sprintf("%.0e", value) for value in result.errors], " "))
        catch problem
            println(rpad(item["name"], 25), "ERROR ", first(sprint(showerror, problem), 200))
        end
        flush(stdout)
    end
end

end

if abspath(PROGRAM_FILE) == @__FILE__
    SimscapeValveSweep.run(ARGS)
end
