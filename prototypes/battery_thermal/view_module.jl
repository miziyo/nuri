# Nuri 과도 열전도 결과를 통신이 필요 없는 단일 화면에 담는다.
module BatteryView

using Base64
using TOML

include("run_transient.jl")
using .ModuleHistory

include("edit_layout.jl")

export render_module_view, run_module_view, prepare_layout

# 화면에 원본 1D 회로와 개인 경로를 넣지 않는다. 파일은 표준 3D 입력과 계산 결과만 쓴다.
function read_boxes(case)
    if case["case"]["solver"] != "heat3d_transient"
        throw(ArgumentError("시간별 3D 전지 결과를 선택하세요."))
    end
    boxes = NamedTuple[]
    for part in case["part"]
        name = part["name"]
        if !isa(name, String) || !occursin(r"^[\p{L}\p{N}_][\p{L}\p{N}_.-]{0,79}\z", name)
            throw(ArgumentError("표시할 수 없는 전지 이름입니다."))
        end
        shape = only(part["geometry"]["shapes"])
        if shape["type"] != "box"
            throw(ArgumentError("전지와 냉각판은 직육면체여야 합니다."))
        end
        size_m = Float64.(shape["size"])
        center_m = Float64.(shape["center"])
        if length(size_m) != 3 || length(center_m) != 3 || !all(isfinite, center_m)
            throw(ArgumentError("부품의 3차원 좌표를 확인하세요."))
        end
        if !all(isfinite, size_m) || minimum(size_m) <= 0
            throw(ArgumentError("부품의 길이는 양의 유한한 값이어야 합니다."))
        end
        push!(boxes, (; name, size_m, center_m))
    end
    names = [box.name for box in boxes]
    if length(names) < 2 || !allunique(names) || last(names) != "plate"
        throw(ArgumentError("전지와 냉각판 이름을 확인하세요."))
    end
    return boxes
end

function values_in_row(fields, count)
    if length(fields) != count
        throw(ArgumentError("저장된 표의 열 개수가 맞지 않습니다."))
    end
    row = parse.(Float64, fields)
    if !all(isfinite, row)
        throw(ArgumentError("실수가 아닌 값이나 무한대가 있습니다."))
    end
    return row
end

function checked_history(data, boxes, stop_s)
    labels = ["time_s", "input_W", "cooling_W", "input_J", "stored_J", "cooling_J", "balance_J", "maximum_K"]
    for box in boxes
        for suffix in ("_center_K", "_peak_K", "_heat_W", "_current_A", "_contact_W")
            push!(labels, box.name * suffix)
        end
    end
    stream = IOBuffer(data)
    if readline(stream) != join(labels, ",")
        throw(ArgumentError("시각별 기록과 3D 입력의 부품 순서가 다릅니다."))
    end
    times_s = Float64[]
    centers_K = [Float64[] for box in boxes]
    for line in eachline(stream)
        row = values_in_row(split(line, ','), length(labels))
        if !isempty(times_s) && row[1] <= last(times_s)
            throw(ArgumentError("기록 시각이 순서대로 늘어나야 합니다."))
        end
        if row[8] != maximum(row[10:5:end])
            throw(ArgumentError("전체 최고 온도와 부품별 최고 온도가 다릅니다."))
        end
        push!(times_s, row[1])
        for i in eachindex(boxes)
            push!(centers_K[i], row[9 + 5 * (i - 1)])
        end
    end
    if length(times_s) < 2 || first(times_s) != 0 || !isapprox(last(times_s), stop_s; rtol=1e-12)
        throw(ArgumentError("3D 입력과 온도 기록의 시간 범위가 다릅니다."))
    end
    return (; times_s, centers_K)
end

# 3D 표본의 부품, 좌표와 시각을 검증한다. 특정 시점의 온도는 Float64 값을 그대로 보낸다.
function pack_field!(output, field, boxes, history)
    header = split(readline(field), ',')
    count = length(history.times_s)
    if length(header) != 4 + count || header[1:4] != ["part", "x_m", "y_m", "z_m"]
        throw(ArgumentError("온도장 파일의 머리글을 확인하세요."))
    end
    if values_in_row(header[5:end], count) != history.times_s
        throw(ArgumentError("온도장과 이력의 기록 시각이 다릅니다."))
    end
    for (number, box) in enumerate(boxes)
        origin_m = box.center_m .- box.size_m ./ 2
        for height in 0:12, row in 0:8, column in 0:8
            columns = split(readline(field), ',')
            if first(columns) != box.name
                throw(ArgumentError("온도장의 부품 이름 또는 표본 개수가 다릅니다."))
            end
            sample = values_in_row(@view(columns[2:end]), count + 3)
            position_m = origin_m .+ box.size_m .* [column / 8, row / 8, height / 12]
            for i in 1:3
                if !isapprox(sample[i], position_m[i]; atol=1e-14, rtol=1e-12)
                    throw(ArgumentError("온도장 좌표가 3D 입력과 맞지 않습니다."))
                end
            end
            if column == 4 && row == 4 && height == 6
                for i in 1:count
                    if !isapprox(sample[i + 3], history.centers_K[number][i]; atol=1e-8, rtol=0)
                        throw(ArgumentError("부품의 중심 온도와 온도장 값이 다릅니다."))
                    end
                end
            end
            # 브라우저에서 부품 → 좌표 → 시각 순서로 읽는다. 좌표도 원래 CSV의 정밀도를 보존한다.
            write(output, htol.(reinterpret(UInt64, sample)))
        end
    end
    if !eof(field)
        throw(ArgumentError("부품 목록에 없는 온도 표본이 있습니다."))
    end
    return nothing
end

function embedded_view(stream, folder, model, log, boxes, history)
    template = read(joinpath(@__DIR__, "module_view.html.in"), String)
    parts = split(template, "__NURI_DATA__")
    if length(parts) != 4
        error("결과 화면 틀의 데이터 위치가 올바르지 않습니다.")
    end
    write(stream, parts[1], base64encode(model), parts[2], base64encode(log), parts[3])
    encoded = Base64EncodePipe(stream)
    try
        open(joinpath(folder, "field.csv"), "r") do field
            pack_field!(encoded, field, boxes, history)
        end
    finally
        close(encoded)
    end
    write(stream, parts[4])
    return nothing
end

"""
    render_module_view(folder; output=joinpath(folder, "view.html"))

이미 푼 3D 결과에서 T(x, y, z, t) [K]와 E입력 − E저장 − E방열 [J]을 읽어
브라우저에서 열 수 있는 파일로 만든다. 온도 이력과 공간 표본이 맞을 때만 저장한다.
"""
function render_module_view(folder; output=joinpath(folder, "view.html"))
    if ispath(output) || islink(output)
        throw(ArgumentError("새 결과 화면 파일을 지정하세요."))
    end
    model = read(joinpath(folder, "case.toml"), String)
    log = read(joinpath(folder, "history.csv"), String)
    case = TOML.parse(model)
    boxes = read_boxes(case)
    history = checked_history(log, boxes, case["time"]["end_time"])
    mktemp(dirname(abspath(output))) do path, stream
        embedded_view(stream, folder, model, log, boxes, history)
        close(stream)
        mv(path, output)
    end
    return output
end

"""
    run_module_view(source, folder; spacing_m=0.004, substeps=1, layout_file=nothing)

Nuri 1D 전지의 발열 Q(t)를 체적 열원 q(t) = Q(t) / V로 바꾼다.
과도 열전도 M dT/dt + K T = F(t)를 풀고 표준 입력, 표본, 이력, 결과 화면을 한 폴더에 쓴다.
"""
function run_module_view(source, folder; spacing_m=0.004, substeps=1, layout_file=nothing)
    calculation = solve_history(source, folder; spacing_m, substeps, layout_file)
    write_temperature_samples(joinpath(folder, "field.csv"), calculation)
    path = render_module_view(folder)
    return (; path, history=calculation.history)
end

end

if abspath(PROGRAM_FILE) == @__FILE__
    using .BatteryView
    if length(ARGS) in 3:4 && ARGS[1] == "--layout"
        layout = length(ARGS) == 4 ? ARGS[4] : nothing
        println("배치 편집 ", prepare_layout(ARGS[2], ARGS[3]; layout_file=layout))
    elseif length(ARGS) == 2 && ARGS[1] == "--render"
        println("결과 화면 ", render_module_view(ARGS[2]))
    elseif length(ARGS) in 2:5 && ARGS[1] ∉ ("--render", "--layout")
        spacing_m = length(ARGS) >= 3 ? parse(Float64, ARGS[3]) : 0.004
        substeps = length(ARGS) >= 4 ? parse(Int, ARGS[4]) : 1
        layout = length(ARGS) == 5 ? ARGS[5] : nothing
        result = run_module_view(ARGS[1], ARGS[2]; spacing_m, substeps, layout_file=layout)
        hottest = result.history.hottest
        println("최고 온도 ", hottest.maximum_K - 273.15, " °C, 시각 ", hottest.time_s, " s")
        println("결과 화면 ", result.path)
    else
        error("view_module.jl 회로.toml 새결과폴더 [격자간격_m] [시간분할수] [열배치.toml] 또는 --render 결과폴더 또는 --layout 회로.toml 새화면.html [열배치.toml]")
    end
end
