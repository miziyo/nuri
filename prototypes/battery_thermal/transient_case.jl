# 1D에 저장한 전지별 발열 시각을 보존해 표준 Nuri 과도 열전도 케이스를 쓴다.
module TransientModule

using NuriCore
using TOML
include("native_case.jl")
using .NativeModule

export transient_module_case, write_transient_case

function heat_capacity(settings, kind)
    density = NativeModule.ModuleThermal.scalar(settings, kind * "_density_kg_m3"; positive=true)
    specific = NativeModule.ModuleThermal.scalar(settings, kind * "_specific_heat_J_kgK"; positive=true)
    if density * specific <= 0 || !isfinite(density * specific)
        throw(ArgumentError("체적 열용량 ρc [J/(m³ K)]을 확인하세요."))
    end
    return (; density, specific)
end

# 값의 최댓값으로 크기를 정해 흔히 쓰는 W/m³와 무차원 배율로 나눈다.
# 시간 평균이 0이어도 가열과 냉각이 함께 있으면 표에 모두 남긴다.
function thermal_load(times_s, heat_W, volume_m3)
    if isempty(heat_W) || length(times_s) != length(heat_W) || !all(isfinite, heat_W)
        throw(ArgumentError("시각별로 유한한 발열 [W]이 필요합니다."))
    end
    scale_W = maximum(abs, heat_W)
    if !isfinite(volume_m3) || volume_m3 <= 0 || !isfinite(scale_W / volume_m3)
        throw(ArgumentError("셀 부피 [m³]와 발열 [W]의 단위를 확인하세요."))
    end
    if all(==(first(heat_W)), heat_W)
        return Dict{String, Any}("volumetric" => first(heat_W) / volume_m3)
    end
    profile = Dict{String, Any}("type" => "table", "times" => copy(times_s), "factors" => heat_W ./ scale_W)
    return Dict{String, Any}("volumetric" => scale_W / volume_m3, "time_profile" => profile)
end

function sample_spacing_s(times_s)
    if length(times_s) < 2 || !all(isfinite, times_s) || first(times_s) != 0 || last(times_s) <= 0
        throw(ArgumentError("0초에서 시작해 증가하는 회로 기록이 필요합니다."))
    end
    spacing_s = last(times_s) / (length(times_s) - 1)
    for i in 2:length(times_s)
        gap_s = times_s[i] - times_s[i - 1]
        if gap_s <= 0 || abs(gap_s - spacing_s) > 8 * eps(last(times_s))
            throw(ArgumentError("1D 회로의 출력 간격 [s]이 일정해야 합니다."))
        end
    end
    return spacing_s
end

"""
    transient_module_case(original, layout, inertia; spacing_m=0.004, substeps=1)

셀별 체적 열원 qᵢ(t) = Qᵢ(t) / Vᵢ와 ρc ∂T/∂t = ∇·(k∇T) + qᵢ(t)를 푸는 3D 입력을 만든다.
회로가 저장한 발열 사이를 직선으로 이으며, 두 표본 사이를 substeps번 나누어 적분한다.
전기적인 불연속이 있는 경우 원래 회로의 기록 간격부터 줄여야 한다.
"""
function transient_module_case(original, layout, inertia; spacing_m=0.004, substeps=1)
    valid_type = substeps isa Integer
    if !valid_type || substeps isa Bool || substeps < 1 || substeps > typemax(Int)
        throw(ArgumentError("1D 기록 구간마다 적용할 3D 시간 분할 수는 양의 정수여야 합니다."))
    end
    if !isa(inertia, AbstractDict)
        throw(ArgumentError("thermal_inertia는 열용량과 처음 온도를 담은 표여야 합니다."))
    end
    cell = heat_capacity(inertia, "cell")
    plate = heat_capacity(inertia, "plate")
    initial_K = NativeModule.ModuleThermal.scalar(inertia, "initial_K"; positive=true)
    converted = native_module_case(original, layout; spacing_m=spacing_m)
    trace = converted.trace
    dt = sample_spacing_s(trace.time_s) / substeps
    if dt <= 0 || last(trace.time_s) / dt >= typemax(Int)
        throw(ArgumentError("3D 시간 분할 수가 너무 큽니다."))
    end
    params = converted.generated
    params["case"]["solver"] = "heat3d_transient"
    params["case"]["name"] = "module_transient"
    params["time"] = Dict{String, Any}("initial_temperature" => initial_K, "end_time" => last(trace.time_s),
        "time_step" => dt, "save_every" => Int(substeps))
    for part in params["part"]
        name = part["name"]
        material = name == "plate" ? plate : cell
        part["material"]["density"] = material.density
        part["material"]["specific_heat"] = material.specific
        if name != "plate"
            volume_m3 = prod(only(part["geometry"]["shapes"])["size"])
            part["source"] = thermal_load(trace.time_s, trace.power_W[name], volume_m3)
        end
    end
    energy_J = Dict(name => mean_W * last(trace.time_s) for (name, mean_W) in converted.powers)
    return (; generated=params, trace, energy_J)
end

"""
    write_transient_case(source, target; layout_file=nothing, spacing_m=0.004, substeps=1)

표본 사이를 직선으로 잇는 발열의 에너지 E = Σ (Qₖ + Qₖ₊₁) Δt / 2 [J]를 보존한다.
원본 또는 별도 TOML에 thermal_layout과 thermal_inertia를 지정한다. 기존 출력은 덮지 않는다.
"""
function write_transient_case(source, target; layout_file=nothing, spacing_m=0.004, substeps=1)
    if ispath(target)
        throw(ArgumentError("새 결과 파일 이름을 지정하세요."))
    end
    original = NuriCore.load_case(source)
    data = layout_file === nothing ? original.params : TOML.parsefile(layout_file)
    if !haskey(data, "thermal_layout") || !haskey(data, "thermal_inertia")
        throw(ArgumentError("배치 thermal_layout과 열용량 thermal_inertia가 모두 필요합니다."))
    end
    converted = transient_module_case(original, data["thermal_layout"], data["thermal_inertia"];
        spacing_m=spacing_m, substeps=substeps)
    open(target, "w") do stream
        TOML.print(stream, converted.generated; sorted=true)
    end
    return converted
end

end

if abspath(PROGRAM_FILE) == @__FILE__
    using .TransientModule
    if length(ARGS) ∉ 2:5
        error("transient_case.jl 회로.toml 새3D.toml [격자간격_m] [시간분할수] [열배치.toml]")
    end
    spacing_m = length(ARGS) >= 3 ? parse(Float64, ARGS[3]) : 0.004
    substeps = length(ARGS) >= 4 ? parse(Int, ARGS[4]) : 1
    layout_file = length(ARGS) == 5 ? ARGS[5] : nothing
    output = write_transient_case(ARGS[1], ARGS[2]; spacing_m, substeps, layout_file)
    println("기록한 시각 수 ", length(output.trace.time_s))
    for name in sort(collect(keys(output.energy_J)))
        println(name, " ", output.energy_J[name], " J")
    end
    println("셀의 총 발열량 ", sum(values(output.energy_J)), " J")
end
