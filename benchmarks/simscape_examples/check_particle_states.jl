# 311o 예제에서 포트 대조와 별개로 전지의 상태를 읽는다. 외부 자료는 읽기 전용이다.
# 사용법은 julia benchmarks/simscape_examples/check_particle_states.jl <Battery 예제 모음 폴더> 이다.
module ParticleExampleCheck

using Test
using Statistics: mean
using NuriCore
using NuriSystem
using NuriNetwork

include(joinpath(@__DIR__, "SimscapeExamples.jl"))
const Examples = SimscapeExamples
const SysSim = NuriSystem

# 기록 순간의 보간 상태를 추가로 보관한다. 원래의 기록 함수로 만든 출력은 다시 비교한다.
struct CellTrace
    outputs::Dict{String, Matrix{Float64}}
    states::Matrix{Float64}
    rows::UnitRange{Int}
end

"""
    record_dense_sample!(trace::CellTrace, rhs, state, t, index)

기록 시각 t [s]마다 보간된 전지 상태 x(t)를 보관하고 표준 출력 y(t) = g(x(t), u(t), t)를 기록한다.
"""
function NuriSystem.record_dense_sample!(trace::CellTrace, rhs, state, t, index)
    trace.states[:, index] .= view(state, trace.rows)
    NuriSystem.record_dense_sample!(trace.outputs, rhs, state, t, index)
    return nothing
end

function cell_trace(case_path, model_output)
    loaded = NuriCore.load_case(case_path)
    system = SysSim.system_from_case(loaded)
    sim = loaded.params["simulation"]
    method = SysSim.simulation_method(sim)
    @assert !get(sim, "steady_start", false)
    times = model_output.t
    rhs, x = SysSim.prepare_simulation(system)
    locations = Tuple{Int, Int}[]
    for (i, block) in enumerate(system.blocks)
        if isa(block, NuriNetwork.NetworkBlock)
            for (n, component) in enumerate(block.components)
                if isa(component, BatterySingleParticle)
                    push!(locations, (i, n))
                end
            end
        end
    end
    i, n = only(locations)
    net = system.blocks[i]
    battery = net.components[n]
    rows = rhs.ranges[i][net.views[n].states]
    outputs = Dict(name => fill(NaN, size(values)) for (name, values) in model_output.outputs)
    trace = CellTrace(outputs, fill(NaN, length(rows), length(times)), rows)
    if any(block -> SysSim.n_events(block) > 0, system.blocks)
        event_method = SysSim.event_simulation_method(system, method, last(times))
        _, ranges, _, _ = SysSim.system_event_layout(system)
        SysSim.initialize_from_inputs!(rhs, x, 0.0, ranges)
        integrator, event_log = SysSim.event_integrator(system, event_method, rhs, x, times)
        sources = findall(block -> block isa SysSim.IndexedSignalSource, system.blocks)
        SysSim.record_dense_outputs!(trace, rhs, integrator, x, times, sources)
        @test event_log == model_output.events
    else
        method = SysSim.history_simulation_method(system, method)
        SysSim.initialize_from_inputs!(rhs, x, 0.0)
        integrator = SysSim.simulation_integrator(method, rhs, x, times)
        SysSim.record_dense_outputs!(trace, rhs, integrator, x, times)
    end
    @test all(isfinite, trace.states)
    @test isequal(trace.outputs, model_output.outputs)
    return battery, trace.states
end

# 비교할 값은 Nuri 상태와 입력 매개변수에서만 계산한다.
function cell_signals(battery, state)
    params = battery.p
    @assert !params.sei && !params.plating
    @assert size(state, 1) == params.N_a + params.N_c + params.n_a + params.n_s + params.n_c + 1
    signals = Dict{String, Vector{Float64}}()
    function put(key, unit, values)
        @assert !haskey(signals, "$key|$unit")
        signals["$key|$unit"] = values
    end
    offset = 0
    for (label, count, maximum_c, lower, upper) in (("anodeModel", params.N_a, params.cmax_a, params.xmin_a, params.xmax_a),
            ("cathodeModel", params.N_c, params.cmax_c, params.xmin_c, params.xmax_c))
        for k in 1:count
            put("$label.shellConcentration($k)", "mol/m^3", state[offset + k, :])
            put("$label.shellStoichiometry($k)", "1", state[offset + k, :] ./ maximum_c)
        end
        average = [NuriNetwork.bsp_particle_mean(values, offset, count) / maximum_c for values in eachcol(state)]
        put("$label.averageStoichiometry", "1", average)
        normalized = (average .- lower) ./ (upper - lower)
        put("$label.normalizedAverageStoichiometry", "1", normalized)
        surface = state[offset + count, :] ./ maximum_c
        put("$label.normalizedSurfaceStoichiometry", "1", (surface .- lower) ./ (upper - lower))
        if label == "anodeModel"
            put("stateOfCharge", "1", normalized)
        end
        offset += count
    end
    for (region, cells) in (("Anode", params.n_a), ("Separator", params.n_s), ("Cathode", params.n_c))
        for k in 1:cells
            put("electrolyteModel.concentration$region($k)", "mol/m^3", state[offset + k, :])
        end
        average = vec(mean(state[offset+1:offset+cells, :]; dims=1))
        put("electrolyteModel.averageConcentration$region", "mol/m^3", average)
        offset += cells
    end
    put("thermalModel.batteryTemperature", "K", state[end, :])
    put("thermalModel.cellTemperature", "K", state[end, :])
    return signals
end

function check_example(root, name)
    folder = joinpath(root, name)
    reference = Examples.read_reference(joinpath(folder, name * ".ref.csv"))
    @test all(isfinite, reference.times)
    @test length(reference.times) == 401
    @test length(reference.names) == 212
    @test allunique(reference.names)
    @test all(isfinite, reference.values)
    @test all(diff(reference.times) .> 0)
    example, battery, states = mktempdir() do work
        path = joinpath(work, "example.toml")
        example = Examples.run_example(folder; case_path=path)
        component, recorded = cell_trace(path, example.result)
        return example, component, recorded
    end
    # 기준 시각과 등간격 기록의 차이가 10 ns 이내인지 확인한다. 기록 위치를 옮기지 않는다.
    @test maximum(abs.(reference.times .- example.result.t)) <= 1e-8
    @test length(example.errors) == 4
    basic = Set(("Battery Single Particle|p.v|V", "Battery Single Particle|H.T|K",
        "Temperature Source|A.T|K", "Display:1|Clock:1|signal"))
    @test Set(err.name for err in example.errors) == basic
    # 현재 남는 경고는 그래프에 표시할 탐침뿐이다. 입력 필터 등 다른 경고를 허용하지 않는다.
    @test length(example.warnings) <= 8
    @test all(message -> startswith(message, "그래프 ") && endswith(message, " SimscapeProbe"), example.warnings)
    for err in example.errors
        @test isfinite(err.scale) && err.scale > 0
        @test err.events == 0
        @test Examples.relative(err) < 1e-4
    end
    signals = cell_signals(battery, states)
    scales = Examples.column_scales(reference)
    @test all(scale -> isfinite(scale) && scale > 0, scales)
    seen = Set{String}()
    errors = Dict{String, Float64}()
    # 열 이름과 단위가 일치할 때만 비교한다. 시간 이동이나 사건 제외는 없다.
    for (index, full_name) in enumerate(reference.names)
        if !startswith(full_name, "Battery Single Particle|")
            continue
        end
        key = split(full_name, '|'; limit=2)[2]
        if !haskey(signals, key)
            continue
        end
        @assert key ∉ seen
        push!(seen, key)
        expected = reference.values[:, index]
        difference = abs.(expected .- signals[key])
        errors[key] = maximum(difference) / scales[index]
        @test errors[key] < 1e-4
    end
    @test seen == Set(keys(signals))
    @test length(seen) == 112
    # 같은 상태에서 계산한 농도와 농도 비가 들어 있다. 독립 관측량의 수와 구별한다.
    worst, label = findmax(errors)
    println(name, " 기본 열 ", length(example.errors), ", 추가 열 ", length(seen), ", 전체 열 ", example.columns)
    println("추가 열 최대 상대오차 ", worst, " (", label, "), 충전 상태 ", errors["stateOfCharge|1"])
    println("기본 열 최대 상대오차 ", maximum(Examples.relative, example.errors))
    println("변환 경고 ", length(example.warnings), "건")
    flush(stdout)
end

function main(root)
    for name in ("BatterySingleParticleDiffusion", "BatterySingleParticleVolumeFraction")
        @testset "311o $name" begin
            check_example(root, name)
        end
    end
    return nothing
end
main(only(ARGS))

end
