# 치수·물성·접촉 계수와 평판 대류가 같을 때 부품별 온도 상승을 한 번만 계산한다.
module ResponseModule

using LinearAlgebra
using TOML
import NuriCore
import NuriHeat3D as Heat
include("solve_optional.jl")
using .OptionalThermal
using .OptionalThermal.NativeModule

export prepare_response, solve_response, response_temperature, response_samples

"""
    prepare_response(source; spacing_m=0.004)

온도에 무관한 선형 정상 열전도에서 셀마다 1 W에 대응하는 하중 벡터 fⱼ를 만든다.
다른 열원과 복사 경계가 없는 평판 모듈만 지원한다. 모든 셀이 0 W면 해는 냉각수 온도와 같다.
"""
function prepare_response(source; spacing_m=0.004)
    original = NuriCore.load_case(source)
    drawing = original.params["thermal_layout"]
    module_input = native_module_case(original, drawing; spacing_m=spacing_m)
    params = module_input.generated
    case = deepcopy(params)
    for part in case["part"]
        if part["name"] == "plate"
            continue
        end
        size_m = only(part["geometry"]["shapes"])["size"]
        part["source"]["volumetric"] = 1.0 / prod(size_m)
    end
    assembly, settings = Heat.heat_assembly_from_case(case)
    space = Heat.assembly_space(assembly, settings)
    operator = Heat.assemble_operator(assembly, space)
    Heat.check_temperature_level(assembly, operator.links)
    names = assembly.names[1:end-1]
    if last(assembly.names) != "plate" || length(operator.links) != length(names)
        throw(ArgumentError("모든 셀이 냉각판에 한 번씩 닿아야 합니다."))
    end
    sources = zeros(Heat.free_count(space), length(names))
    for index in eachindex(names)
        rows = Heat.part_free(space, index)
        sources[rows, index] .= Heat.assemble_load(operator.parts[index], 0.0)
        if abs(sum(view(sources, :, index)) - 1.0) > 1e-8
            throw(ArgumentError("셀 $(names[index])의 단위 열원이 1 W와 다릅니다. 격자 간격을 줄여 보세요."))
        end
    end
    return (; operator, sources, names, coolant_K=Float64(drawing["coolant_K"]), params,
        powers=module_input.powers, trace=module_input.trace)
end

"""
    solve_response(setup; mode=:cpu, python="")

각 셀을 차례로 1 W만 가열한 온도 상승 R을 계산한다. K R = [f₁ … fₙ]이다.
CPU는 하나의 전처리기를 공유하고, 외부 GPU는 한 번 올린 희소행렬을 재사용한다.
"""
function solve_response(setup; mode=:cpu, python="")
    matrix = setup.operator.stiffness
    if mode == :gpu
        values, iterations = OptionalThermal.offload_columns(setup.operator, setup.sources, python)
    elseif mode == :cpu
        values = similar(setup.sources)
        iterations = Int[]
        factors = Heat.incomplete_cholesky(matrix)
        for i in axes(setup.sources, 2)
            column, stats = Heat.solve_spd(matrix, setup.sources[:, i]; preconditioner=factors, tolerance=1e-10)
            values[:, i] .= column
            push!(iterations, stats.iterations)
        end
    else
        throw(ArgumentError("cpu 또는 gpu를 지정하세요."))
    end
    residuals = Float64[]
    for i in axes(setup.sources, 2)
        load = view(setup.sources, :, i)
        residual = norm(matrix * view(values, :, i) - load) / norm(load)
        if !isfinite(residual) || residual > 1e-9
            throw(ErrorException("셀 $(setup.names[i])의 열 응답 잔차가 큽니다."))
        end
        push!(residuals, residual)
    end
    return (; setup, values, iterations, residuals, mode)
end

"""
    response_temperature(response, powers_W)

같은 격자에서 정상 온도 T = T_∞ + R Q [K]를 구한다. 발열 Q [W]는 반드시 이름으로 대응시킨다.
시간에 따라 달라지는 발열의 과도 열응답에는 이 식을 쓸 수 없다.
"""
function response_temperature(response, powers_W)
    setup = response.setup
    if Set(keys(powers_W)) != Set(setup.names)
        throw(ArgumentError("각 셀의 이름과 발열을 한 번씩 지정하세요."))
    end
    power = Float64[]
    for name in setup.names
        value = powers_W[name]
        if !(value isa Real) || value isa Bool || !isfinite(value)
            throw(ArgumentError("셀 $(name)의 발열은 유한한 실수여야 합니다."))
        end
        push!(power, value)
    end
    free_K = setup.coolant_K .+ response.values * power
    if !all(isfinite, free_K) || minimum(free_K) <= 0
        throw(ArgumentError("발열과 냉각 조건에서 절대 온도를 확인하세요."))
    end
    return Heat.expand_solution(setup.operator.space, free_K)
end

"""
    response_samples(response, file)

부품별 9 × 9 × 13 표본점에서 각 셀의 열 응답 Rᵢⱼ [K/W]를 기록한다.
"""
function response_samples(response, file)
    if ispath(file)
        throw(ArgumentError("새 표본 파일을 지정하세요."))
    end
    setup = response.setup
    space = setup.operator.space
    open(file, "w") do stream
        println(stream, join(["source", "part", "i", "j", "k", "delta_K_W"], ","))
        for (column, source_name) in enumerate(setup.names)
            temperatures = Heat.expand_solution(space, response.values[:, column])
            for (index, part) in enumerate(setup.params["part"])
                shape = only(part["geometry"]["shapes"])
                size_m = shape["size"]
                corner = shape["center"] .- size_m ./ 2
                local_values = view(temperatures, Heat.part_nodes(space, index))
                for k in 0:12, row in 0:8, i in 0:8
                    point = Tuple(corner .+ size_m .* [i / 8, row / 8, k / 12])
                    value = Heat.surface_temperature(space.parts[index], local_values, point)
                    if value === nothing || !isfinite(value)
                        throw(ErrorException("부품 표면의 열 응답을 찾지 못했습니다."))
                    end
                    println(stream, join((source_name, part["name"], i, row, k, value), ","))
                end
            end
        end
    end
    return nothing
end

end

if abspath(PROGRAM_FILE) == @__FILE__
    using .ResponseModule
    if length(ARGS) ∉ 4:5
        error("response.jl 회로.toml 응답.csv 격자간격_m cpu|gpu [파이썬경로]")
    end
    input = prepare_response(ARGS[1]; spacing_m=parse(Float64, ARGS[3]))
    python = length(ARGS) == 5 ? ARGS[5] : ""
    result = solve_response(input; mode=Symbol(ARGS[4]), python=python)
    response_samples(result, ARGS[2])
    println("최대 상대 잔차 ", maximum(result.residuals))
    println("기준 정상 최고 온도 ", maximum(response_temperature(result, input.powers)) - 273.15, " °C")
end
