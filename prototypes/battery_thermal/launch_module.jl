# 파일 두 개를 어떤 순서로 주어도 회로와 배치표를 구별한다.
module ModuleLauncher

using TOML
include("view_module.jl")
using .BatteryView

export choose_inputs, launch_module

is_system(data) = get(get(data, "case", Dict()), "solver", "") == "system"
contains_layout(data) = haskey(data, "thermal_layout") || haskey(data, "thermal_inertia")

"""
    choose_inputs(files)

Nuri 1D system과 선택 배치표를 구분한다. 별도 표가 있으면 원본에 든 치수와 열 물성보다 우선한다.
"""
function choose_inputs(files)
    paths = [abspath(file) for file in files if !isempty(file)]
    if isempty(paths)
        return choose_inputs([joinpath(@__DIR__, "drive5.toml")])
    end
    if length(paths) > 2
        throw(ArgumentError("회로와 선택 사항인 배치표까지 두 파일만 지정하세요."))
    end
    for file in paths
        if !isfile(file) || lowercase(splitext(file)[2]) != ".toml"
            throw(ArgumentError("읽을 수 있는 Nuri 입력 파일(.toml)을 지정하세요."))
        end
    end
    data = TOML.parsefile.(paths)
    if length(paths) == 2
        indices = findall(is_system, data)
        if length(indices) != 1 || !contains_layout(data[3 - only(indices)])
            throw(ArgumentError("Nuri 1D 회로 하나와 열 배치표 하나가 필요합니다."))
        end
        return paths[only(indices)], paths[3 - only(indices)]
    end
    source = only(paths)
    if is_system(only(data))
        sidecar = first(splitext(source)) * ".layout.toml"
        if isfile(sidecar)
            settings = TOML.parsefile(sidecar)
            if is_system(settings) || !contains_layout(settings)
                throw(ArgumentError("회로 옆의 .layout.toml이 별도 배치표인지 확인하세요."))
            end
            return source, sidecar
        end
        return source, nothing
    end
    if contains_layout(only(data)) && endswith(source, ".layout.toml")
        circuit = chopsuffix(source, ".layout.toml") * ".toml"
        if isfile(circuit)
            return choose_inputs([circuit, source])
        end
    end
    throw(ArgumentError("배치표와 원본 1D 회로를 함께 지정하거나 원본 회로만 지정하세요."))
end

function next_folder(root)
    mkpath(root)
    i = 1
    while true
        folder = joinpath(root, "run-" * lpad(string(i), 3, '0'))
        if !ispath(folder) && !islink(folder)
            return folder
        end
        i += 1
    end
end

function grid_spacing(settings, supplied)
    if !isnothing(supplied)
        if !(supplied isa Real) || supplied isa Bool || !isfinite(supplied) || supplied <= 0
            throw(ArgumentError("직접 정하는 격자 간격 [m]은 양의 유한한 값이어야 합니다."))
        end
        return Float64(supplied)
    end
    thermal = BatteryView.NativeLayout.ModuleThermal
    layout = settings["thermal_layout"]
    size_m = thermal.dimensions(layout, "cell_size_m", 3)
    plate_m = thermal.scalar(layout, "plate_thickness_m"; positive=true)
    return min(0.004, minimum(size_m), plate_m)
end

"""
    launch_module(files, root; edit=false, spacing_m=nothing, substeps=2)

배치가 없거나 edit가 참이면 편집 화면을 만든다. 배치가 있으면 셀별 q(t) = Q(t)/V의 3D 온도장을 푼다.
자동 격자 간격은 h = min(4 mm, 셀의 가장 짧은 변, 판 두께)다. 원본 1D 입력은 바꾸지 않는다.
"""
function launch_module(files, root; edit=false, spacing_m=nothing, substeps=2)
    source, layout_file = choose_inputs(files)
    settings = TOML.parsefile(something(layout_file, source))
    if !edit && isnothing(layout_file) && samefile(source, joinpath(@__DIR__, "drive5.toml"))
        layout_file = joinpath(@__DIR__, "layout5.toml")
        settings = TOML.parsefile(layout_file)
    end
    out = next_folder(abspath(root))
    println("회로 파일  ", source)
    if !isnothing(layout_file)
        println("배치 파일  ", layout_file)
    end
    if edit || !contains_layout(settings)
        mkdir(out)
        path = prepare_layout(source, joinpath(out, "layout.html"); layout_file)
        println("배치표를 저장한 뒤 원본 1D 회로와 함께 다시 실행하세요.")
        println("편집 화면  ", path)
        return path
    end
    if !haskey(settings, "thermal_layout") || !haskey(settings, "thermal_inertia")
        throw(ArgumentError("배치와 열용량 중 한쪽만 있습니다. 두 표를 모두 지정하세요."))
    end
    spacing = grid_spacing(settings, spacing_m)
    println("격자 간격  ", spacing * 1000, " mm     시간 분할  ", substeps)
    if isnothing(spacing_m)
        println("자동 설정  4 mm와 가장 얇은 부품 두께 중 작은 값을 사용합니다.")
    end
    println("1D의 셀별 발열로 시간에 따른 3D 온도를 계산합니다.")
    flush(stdout)
    result = run_module_view(source, out; spacing_m=spacing, substeps, layout_file)
    point = result.history.hottest
    println("최고 온도  ", round(point.maximum_K - 273.15; digits=5), " °C     시각  ", point.time_s, " s")
    println("결과 파일  ", result.path)
    return result.path
end

end

if abspath(PROGRAM_FILE) == @__FILE__
    using .ModuleLauncher
    if length(ARGS) ∉ 2:4 || ARGS[1] ∉ ("edit", "run")
        error("launch_module.jl edit|run 결과상위폴더 [1D회로.toml] [열배치.toml]")
    end
    launch_module(ARGS[3:end], ARGS[2]; edit=ARGS[1] == "edit")
end
