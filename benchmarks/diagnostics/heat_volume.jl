# 마지막 3D 열전도장의 절점 온도와 부피 적분점 온도를 구분한다.
# 실행은 저장소 루트에서 heat_volume.jl CASE.toml [LOW_K HIGH_K] 순으로 한다.
module HeatVolume

import NuriCore
import NuriHeat3D

function finite_scalar(value)
    return isa(value, Real) && !isa(value, Bool) && isfinite(value) && isfinite(Float64(value))
end

function limits(bounds)
    if isnothing(bounds)
        return nothing
    end
    if !isa(bounds, Tuple) && !isa(bounds, AbstractVector)
        throw(ArgumentError("temperature bounds must be a pair"))
    end
    if length(bounds) != 2 || !all(finite_scalar, bounds)
        throw(ArgumentError("two finite temperature bounds in K are required"))
    end
    low_K, high_K = Float64.(bounds)
    if low_K < 0 || low_K > high_K
        throw(ArgumentError("temperature bounds must satisfy 0 <= low_K <= high_K"))
    end
    return low_K, high_K
end

"""
    reference(problem, transient) -> (bounds_K, reason)

발열이 없고 경계 온도가 일정하면 초기 온도와 경계 온도의 최솟값과 최댓값을 쓴다.
정상 해에서는 초기 온도를 빼고, 균질 단열은 경계 목록에 들어 있지 않다.
그 밖의 조건은 범위를 지정할 때만 위반 부피를 계산한다.
"""
function reference(problem, transient)
    data_K = Float64[]
    parts = problem isa NuriHeat3D.HeatAssembly ? problem.problems : (problem,)
    for part in parts
        source = part.source_W_m3
        if !finite_scalar(source) || !iszero(source)
            return nothing, :source_or_unknown
        end
        for condition in part.boundary_conditions
            if !isa(condition, NuriHeat3D.TemperatureBC) || !finite_scalar(condition.temperature_K)
                return nothing, :other_boundary
            end
            push!(data_K, condition.temperature_K)
        end
        if transient
            if !finite_scalar(part.initial_temperature_K)
                return nothing, :unknown_initial
            end
            push!(data_K, part.initial_temperature_K)
        end
    end
    if isempty(data_K)
        return nothing, :no_reference
    end
    return limits(extrema(data_K)), :constant_data
end

const Coordinates = NTuple{3, Float64}

mutable struct Samples
    low_K::Float64
    high_K::Float64
    at_low_m::Coordinates
    at_high_m::Coordinates
    positive::Int
    negative::Int
    zero::Int
    positive_m3::Float64
    negative_m3::Float64
    below_m3::Float64
    above_m3::Float64
end

function Samples()
    origin = (0.0, 0.0, 0.0)
    return Samples(Inf, -Inf, origin, origin, 0, 0, 0, 0.0, 0.0, 0.0, 0.0)
end

function record!(samples, position_m, temperature_K, weight_m3, bounds)
    if !all(finite_scalar, position_m) || !finite_scalar(temperature_K) || !finite_scalar(weight_m3)
        throw(ArgumentError("volume sample must be finite"))
    end
    if iszero(weight_m3)
        samples.zero += 1
        return nothing
    elseif weight_m3 > 0
        samples.positive += 1
        samples.positive_m3 += weight_m3
    else
        samples.negative += 1
        samples.negative_m3 += weight_m3
    end
    if temperature_K < samples.low_K
        samples.low_K = temperature_K
        samples.at_low_m = position_m
    end
    if temperature_K > samples.high_K
        samples.high_K = temperature_K
        samples.at_high_m = position_m
    end
    if !isnothing(bounds)
        if temperature_K < first(bounds)
            samples.below_m3 += weight_m3
        elseif temperature_K > last(bounds)
            samples.above_m3 += weight_m3
        end
    end
    return nothing
end

function summary_of(samples, bounds)
    volume_m3 = samples.positive_m3 + samples.negative_m3
    if !isfinite(volume_m3) || volume_m3 <= 0
        throw(ArgumentError("no positive effective volume"))
    end
    # 부호가 섞인 적분 가중치로 계산한 지시함수 적분은 물리적인 부피 비율을 보장하지 않는다.
    valid = !isnothing(bounds) && iszero(samples.negative)
    outside_m3 = samples.below_m3 + samples.above_m3
    return (min_K=samples.low_K, min_m=samples.at_low_m, max_K=samples.high_K, max_m=samples.at_high_m,
        positive=samples.positive, negative=samples.negative, zero=samples.zero,
        positive_m3=samples.positive_m3, negative_m3=samples.negative_m3, effective_m3=volume_m3,
        below_m3=valid ? samples.below_m3 : missing, above_m3=valid ? samples.above_m3 : missing,
        outside_fraction=valid ? outside_m3 / volume_m3 : missing)
end

function inspect_part(space, values_K, bounds, name)
    discrete = Samples()
    interior = Samples()
    for (i, quadrature) in enumerate(space.quadratures)
        if length(quadrature.volume_points) != length(quadrature.volume_weights)
            throw(DimensionMismatch("volume points and weights"))
        end
        nodal_K = NuriHeat3D.element_values(space, values_K, i)
        # 같은 절점값을 가진 요소에서 분할합의 반올림으로 인한 가짜 초과를 피한다.
        constant_field = all(==(first(nodal_K)), nodal_K)
        for (local_point, weight_m3) in zip(quadrature.volume_points, quadrature.volume_weights)
            position_m = space.element_corners[i] .+ local_point .* space.element_sizes[i]
            temperature_K = constant_field ? first(nodal_K) : sum(NuriHeat3D.q1_shape_values(local_point) .* nodal_K)
            record!(discrete, position_m, temperature_K, weight_m3, bounds)
            distance_m = NuriHeat3D.signed_distance(space.shape, position_m)
            if !isfinite(distance_m)
                throw(ArgumentError("invalid distance to boundary"))
            end
            if distance_m < 0
                record!(interior, position_m, temperature_K, weight_m3, bounds)
            end
        end
    end

    # 형상 밖 절점과 외삽 구속으로 제거한 절점은 같은 집합이 아니다.
    outside = findall(space.node_positions) do position_m
        distance_m = NuriHeat3D.signed_distance(space.shape, position_m)
        if !isfinite(distance_m)
            throw(ArgumentError("invalid nodal distance"))
        end
        return distance_m > 0
    end
    external = isempty(outside) ? missing : extrema(view(values_K, outside))
    inside = interior.positive + interior.negative == 0 ? missing : summary_of(interior, bounds)
    return (; name, all_nodes_K=extrema(values_K), extrapolated_nodes=space.extrapolated_count,
        outside_nodes=length(outside), outside_nodes_K=external,
        quadrature=summary_of(discrete, bounds), strict_inside=inside)
end

"""
    diagnose(space, values_K; bounds=nothing, names=nothing)

각 부품의 마지막 절점 온도에서 Q1 형상함수로 T(x) = Σ Nᵢ(x) Tᵢ [K]를 구한다.
`quadrature`는 부피 적분점 전체이고 `strict_inside`는 형상 부호거리가 음수인 점만 쓴다.
좌표는 m다. 범위를 벗어난 적분점의 가중치 합을 해당 집합의 부피로 나눈 값은 추정량이다.
범위가 없거나 음수 가중치가 있으면 이 비율을 `missing`으로 둔다. 절점 온도를 바꾸지 않는다.
"""
function diagnose(space, values_K::AbstractVector{<:Real}; bounds=nothing, names=nothing)
    Base.require_one_based_indexing(values_K)
    if length(values_K) != NuriHeat3D.node_count(space)
        throw(DimensionMismatch("nodal temperatures"))
    end
    if !all(finite_scalar, values_K)
        throw(ArgumentError("nodal temperatures must be finite numbers"))
    end
    interval = limits(bounds)
    assembly = space isa NuriHeat3D.AssemblySpace
    parts = assembly ? space.parts : (space,)
    if isempty(parts)
        throw(ArgumentError("at least one part is required"))
    end
    if !isnothing(names)
        if !isa(names, Tuple) && !isa(names, AbstractVector)
            throw(ArgumentError("provide one name per part"))
        end
        if length(names) != length(parts)
            throw(DimensionMismatch("part names"))
        end
        if isa(names, AbstractVector)
            Base.require_one_based_indexing(names)
        end
    end
    return map(eachindex(parts)) do i
        field = assembly ? view(values_K, NuriHeat3D.part_nodes(space, i)) : values_K
        name = isnothing(names) ? string(i) : names[i]
        return inspect_part(parts[i], field, interval, name)
    end
end

"""
    combined(rows)

조립품의 위반 비율은 부품별 부피를 더해 Σ Vₒᵤₜ / Σ V로 계산한다.
한 부품이라도 비율을 구할 수 없으면 조립품의 비율도 `missing`이다.
"""
function combined(rows)
    if isempty(rows)
        throw(ArgumentError("no part volumes"))
    end
    total_m3 = sum(row.quadrature.effective_m3 for row in rows)
    if !isfinite(total_m3) || total_m3 <= 0
        throw(ArgumentError("invalid assembly volume"))
    end
    if any(row -> ismissing(row.quadrature.outside_fraction), rows)
        return (assembly_m3=total_m3, outside_fraction=missing)
    end
    outside_m3 = sum(row.quadrature.above_m3 + row.quadrature.below_m3 for row in rows)
    return (assembly_m3=total_m3, outside_fraction=outside_m3 / total_m3)
end

"""
    run_case(path; bounds=nothing)

정상 또는 과도 열전도 파일을 풀고 마지막 시각의 부품별 적분점과 조립품 합계를 반환한다.
`bounds`에 직접 넣은 범위 [K]와 문제에서 읽은 상수 경계의 범위를 구분한다.
"""
function run_case(path; bounds=nothing)
    specified = limits(bounds)
    problem_case = NuriCore.load_case(path)
    if problem_case.solver ∉ ("heat3d_transient", "heat3d_steady")
        throw(ArgumentError("expected heat3d case"))
    end
    transient = problem_case.solver == "heat3d_transient"
    result = NuriHeat3D.run_any_heat_case(problem_case.params; transient)
    automatic, reason = reference(result.problem, transient)
    interval = isnothing(specified) ? automatic : specified
    names = result.problem isa NuriHeat3D.HeatAssembly ? result.problem.names : nothing
    rows = diagnose(result.space, result.temperature_K; bounds=interval, names)
    return (bounds_K=interval, user_interval=!isnothing(specified), automatic=reason, parts=rows, total=combined(rows))
end

function main(args)
    if length(args) ∉ (1, 3)
        throw(ArgumentError("CASE.toml [LOW_K HIGH_K]"))
    end
    bounds = length(args) == 3 ? parse.(Float64, args[2:3]) : nothing
    report = run_case(args[1]; bounds)
    println((bounds_K=report.bounds_K, user_interval=report.user_interval, automatic=report.automatic))
    for row in report.parts
        println(row)
    end
    println(report.total)
    return nothing
end

end

if abspath(PROGRAM_FILE) == @__FILE__
    HeatVolume.main(ARGS)
end
