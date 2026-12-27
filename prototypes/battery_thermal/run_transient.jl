# 표준 Nuri 과도 케이스를 다시 읽고 열용량에 저장된 에너지와 냉각판으로 나간 열을 기록한다.
module ModuleHistory

using LinearAlgebra
using NuriCore
using TOML
import NuriHeat3D as Heat
include("transient_case.jl")
using .TransientModule

export module_history, solve_history, write_history, write_temperature_samples

# 직육면체와 Q1 요소가 겹치는 부분도 직육면체다. 세 축에 대해 각각 일차식이므로
# 그 꼭짓점의 최댓값을 취한다. 잘린 요소에서 재료 밖으로 나간 절점은 경계로 옮겨 읽는다.
function physical_peaks_K(part_space, history_K, box)
    corner = box["center"] .- box["size"] ./ 2
    opposite = box["center"] .+ box["size"] ./ 2
    peaks_K = fill(-Inf, length(history_K))
    for (node, point) in enumerate(part_space.node_positions)
        clipped = ntuple(i -> clamp(point[i], corner[i], opposite[i]), 3)
        if point == clipped
            for i in eachindex(peaks_K)
                peaks_K[i] = max(peaks_K[i], history_K[i][node])
            end
        else
            readings = Heat.surface_temperatures(part_space, history_K, clipped)
            if readings === nothing
                error("부품의 실제 모서리에서 온도를 읽을 수 없습니다.")
            end
            peaks_K .= max.(peaks_K, readings)
        end
    end
    return peaks_K
end

function all_peaks_K(params, space, transient)
    result = Vector{Float64}[]
    for (number, part) in enumerate(params["part"])
        nodes = Heat.part_nodes(space, number)
        history_K = [view(values_K, nodes) for values_K in transient.temperatures_K]
        box = only(part["geometry"]["shapes"])
        push!(result, physical_peaks_K(space.parts[number], history_K, box))
    end
    return result
end

function free_indices(space)
    indices = Int[]
    for i in eachindex(space.parts)
        nodes = Heat.part_nodes(space, i)
        append!(indices, nodes[space.parts[i].free_nodes])
    end
    return indices
end

function to_profile(sources, times_s)
    return Dict(name => NuriCore.TableSignal(times_s, series) for (name, series) in sources)
end

"""
    module_history(run, solution)

전지·평판만 있는 변환기의 출력에서 E저장 = 1ᵀM(T - T₀), Q방열 = 1ᵀK(T - T냉각)를 구한다.
K에는 고체 내부와 접촉 열전도가 포함되지만 전체 합에서는 상쇄되고 판의 대류 항만 남는다.
발열과 방열의 시간 적분은 저장 시각 사이의 사다리꼴 합이다. 단위는 J, W, K와 s다.
"""
function module_history(run, solution)
    params = run.generated
    trace = run.trace
    transient = solution.transient
    if transient === nothing
        throw(ArgumentError("과도 열전도 결과가 필요합니다."))
    end
    boundary = only(params["boundary"])
    if boundary["kind"] != "convection" || boundary["part"] != "plate"
        throw(ArgumentError("냉각판 아래 대류만 있는 전지 조립품을 지정하세요."))
    end
    coolant_K = boundary["ambient"]
    initial_K = params["time"]["initial_temperature"]
    operator = transient.operator
    space = operator.space
    indices = free_indices(space)
    capacity = vec(sum(operator.mass; dims=1))
    film = vec(sum(operator.stiffness; dims=1))
    powers = to_profile(trace.power_W, trace.time_s)
    currents = to_profile(trace.current_A, trace.time_s)
    names = operator.problem.names
    if names != [part["name"] for part in params["part"]]
        throw(ArgumentError("열전도 해의 부품 순서가 입력과 다릅니다."))
    end
    all_peaks = all_peaks_K(params, space, transient)
    input_J = 0.0
    cooling_J = 0.0
    rows = NamedTuple[]
    for (index, t) in enumerate(transient.times_s)
        temperature_K = transient.temperatures_K[index]
        free_K = temperature_K[indices]
        stored_J = dot(capacity, free_K .- initial_K)
        # 각 부품에 속한 식을 더하면 내부 열전도는 지워진다.
        # 셀의 합은 판으로 나간 열, 판의 합에서 대류를 빼면 셀로 돌아간 열이다.
        net_heat_W = operator.stiffness * (free_K .- coolant_K)
        cooling_W = dot(film, free_K .- coolant_K)
        input_W = sum(profile(t) for profile in values(powers))
        if !isempty(rows)
            prior = last(rows)
            dt = t - prior.time_s
            input_J += 0.5 * dt * (prior.input_W + input_W)
            cooling_J += 0.5 * dt * (prior.cooling_W + cooling_W)
        end
        balance_J = input_J - stored_J - cooling_J
        peaks_K = Float64[]
        centers_K = Float64[]
        current_A = Float64[]
        heat_W = Float64[]
        contact_W = Float64[]
        for (number, name) in enumerate(names)
            nodes = Heat.part_nodes(space, number)
            part = params["part"][number]
            center = Tuple(only(part["geometry"]["shapes"])["center"])
            values_K = view(temperature_K, nodes)
            center_K = Heat.surface_temperature(space.parts[number], values_K, center)
            if center_K === nothing || !all(isfinite, values_K)
                error("$(name)의 온도를 읽을 수 없습니다.")
            end
            push!(peaks_K, all_peaks[number][index])
            push!(centers_K, center_K)
            push!(current_A, name == "plate" ? 0.0 : currents[name](t))
            push!(heat_W, name == "plate" ? 0.0 : powers[name](t))
            transfer_W = sum(view(net_heat_W, Heat.part_free(space, number)))
            push!(contact_W, name == "plate" ? transfer_W - cooling_W : transfer_W)
        end
        push!(rows, (; time_s=t, input_W, cooling_W, input_J, stored_J, cooling_J, balance_J,
            maximum_K=maximum(peaks_K), peaks_K, centers_K, current_A, heat_W, contact_W))
    end
    hottest = rows[argmax([row.maximum_K for row in rows])]
    return (; names, rows, hottest, capacity_J_K=sum(capacity), film_W_K=sum(film))
end

"""
    solve_history(source, out; spacing_m=0.004, substeps=1, layout_file=nothing)

Nuri 1D 회로의 발열 q(t) = Q(t) / V를 읽고 M dT/dt + K T = F(t)를 푼다.
새 폴더에 표준 3D TOML을 쓴 뒤 다시 읽고, 발열·방열·저장 열량과 온도의 이력을 저장한다.
"""
function solve_history(source, out; spacing_m=0.004, substeps=1, layout_file=nothing)
    if ispath(out)
        throw(ArgumentError("새 결과 폴더 이름을 지정하세요."))
    end
    mkpath(out)
    target = joinpath(out, "case.toml")
    run = write_transient_case(source, target; spacing_m, substeps, layout_file)
    loaded = NuriCore.load_case(target)
    solution = NuriCore.run_case(loaded)
    history = module_history(run, solution)
    write_history(out, history)
    return (; run, solution, history)
end

"""
    write_history(out, history)

접촉 열전달률은 부품에서 나갈 때 양수다. 시간 t [s]마다 전지별 중심·최고 온도와 열량의 차 E발열 - E저장 - E방열 [J]를 CSV에 쓴다.
"""
function write_history(out, history)
    path = joinpath(out, "history.csv")
    if ispath(path)
        throw(ArgumentError("기존 온도 기록을 덮을 수 없습니다."))
    end
    open(path, "w") do stream
        columns = ["time_s", "input_W", "cooling_W", "input_J", "stored_J", "cooling_J", "balance_J", "maximum_K"]
        for name in history.names
            append!(columns, [name * "_center_K", name * "_peak_K", name * "_heat_W", name * "_current_A", name * "_contact_W"])
        end
        println(stream, join(columns, ","))
        for row in history.rows
            values = Float64[row.time_s, row.input_W, row.cooling_W, row.input_J, row.stored_J, row.cooling_J,
                row.balance_J, row.maximum_K]
            for i in eachindex(history.names)
                append!(values, [row.centers_K[i], row.peaks_K[i], row.heat_W[i], row.current_A[i], row.contact_W[i]])
            end
            println(stream, join(values, ","))
        end
    end
    return nothing
end

"""
    write_temperature_samples(path, calculation)

전지와 판의 9 × 9 × 13 위치에서 T(x,t) = Σ Nⱼ(x) Tⱼ(t) [K]를 계산한다.
좌표는 부품마다 x, y, z 방향 순서로 변한다. 한 줄에 같은 점의 모든 시각을 기록한다.
"""
function write_temperature_samples(path, calculation)
    if ispath(path)
        throw(ArgumentError("온도 표본을 쓸 새 파일을 지정하세요."))
    end
    solution = calculation.solution
    space = solution.space
    transient = solution.transient
    open(path, "w") do stream
        println(stream, "part,x_m,y_m,z_m,", join(transient.times_s, ","))
        for (number, part) in enumerate(calculation.run.generated["part"])
            nodes = Heat.part_nodes(space, number)
            values_K = [view(field_K, nodes) for field_K in transient.temperatures_K]
            box = only(part["geometry"]["shapes"])
            size_m = box["size"]
            origin = box["center"] .- size_m ./ 2
            for height in 0:12, row in 0:8, column in 0:8
                point = Tuple(origin .+ size_m .* [column / 8, row / 8, height / 12])
                readings = Heat.surface_temperatures(space.parts[number], values_K, point)
                if readings === nothing || !all(isfinite, readings)
                    error("시간에 따른 온도를 읽을 수 없습니다. $(part["name"]) $(point)")
                end
                println(stream, part["name"], ",", join(point, ","), ",", join(readings, ","))
            end
        end
    end
    return nothing
end

end

if abspath(PROGRAM_FILE) == @__FILE__
    using .ModuleHistory
    if length(ARGS) ∉ 2:5
        error("run_transient.jl 회로.toml 새결과폴더 [격자간격_m] [시간분할수] [열배치.toml]")
    end
    spacing_m = length(ARGS) >= 3 ? parse(Float64, ARGS[3]) : 0.004
    substeps = length(ARGS) >= 4 ? parse(Int, ARGS[4]) : 1
    layout_file = length(ARGS) == 5 ? ARGS[5] : nothing
    calculation = solve_history(ARGS[1], ARGS[2]; spacing_m, substeps, layout_file)
    write_temperature_samples(joinpath(ARGS[2], "field.csv"), calculation)
    hot = calculation.history.hottest
    final = last(calculation.history.rows)
    println("최고 온도 ", hot.maximum_K - 273.15, " °C, 시각 ", hot.time_s, " s")
    println("끝 온도 ", final.maximum_K - 273.15, " °C, 시각 ", final.time_s, " s")
    println("발열, 저장, 방열, 차이 [J] ", (final.input_J, final.stored_J, final.cooling_J, final.balance_J))
end
