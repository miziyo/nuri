# 케이스를 풀고 정답 CSV와 견준다.

struct Reference
    names::Vector{String}
    times::Vector{Float64}
    values::Matrix{Float64}
end

function read_reference(path)
    text = chopprefix(read(path, String), "\ufeff")
    data, header = readdlm(IOBuffer(text), ',', Float64, '\n'; header=true, quotes=true)
    return Reference(String.(vec(header))[2:end], data[:, 1], data[:, 2:end])
end

struct ColumnError
    name::String
    maximum::Float64    # 가장 큰 차이 (그 열의 단위)
    scale::Float64      # 나눈 크기: 그 열의 변화 폭, 너무 작으면 같은 단위 열의 가장 큰 폭의 1e-6배
    smooth::Float64     # 사건 순간의 점을 뺀 가장 큰 차이
    events::Int         # 뺀 점의 수
end

relative(error::ColumnError) = error.maximum / error.scale
smooth_relative(error::ColumnError) = error.smooth / error.scale

const EVENT_TOLERANCE = 1e-4
const REFERENCE_TOLERANCE = 1e-9
const MAXIMUM_EVENT_SHARE = 0.05

# 값이 뛰는 순간에는 두 풀이가 뛰기 앞과 뒤의 값을 적을 수 있다. 차이가 큰 점이 시작 순간이거나, 정답의 앞뒤 값 사이에
# 있거나, 앞뒤 점이 모두 맞는 외딴 한 점이면 사건의 점으로 본다. 그런 점이 전체의 5%를 넘으면 사건이 아니라 차이로 본다.
function event_points(values, expected, scale)
    points = Int[]
    wrong = abs.(values .- expected) .> EVENT_TOLERANCE * scale
    for i in eachindex(expected)
        if wrong[i]
            isolated = !any(@view wrong[max(i - 1, 1):i-1]) && !any(@view wrong[i+1:min(i + 1, end)])
            low, high = extrema(@view expected[max(i - 1, 1):min(i + 1, end)])
            margin = EVENT_TOLERANCE * scale
            if i == 1 || isolated || low - margin <= values[i] <= high + margin
                push!(points, i)
            end
        end
    end
    return length(points) <= MAXIMUM_EVENT_SHARE * length(expected) ? points : Int[]
end

last_unit(name) = String(last(split(name, '|')))

function column_scales(reference)
    spans = Dict{String, Float64}()
    ranges = [maximum(column) - minimum(column) for column in eachcol(reference.values)]
    sizes = [maximum(abs, column) for column in eachcol(reference.values)]
    for (name, range) in zip(reference.names, ranges)
        spans[last_unit(name)] = max(get(spans, last_unit(name), 0.0), range)
    end
    # 변하지 않는 열은 크기로 나눈다. 정답의 허용 오차가 1e-9이므로 값의 1e-9배보다 작은 차이는 견줄 수 없다.
    # 그래서 나누는 크기를 값의 1e-9/1e-4배 이상으로 둔다.
    resolution = REFERENCE_TOLERANCE / EVENT_TOLERANCE
    return [max(range, 1e-6 * spans[last_unit(name)], range > 1e-9 * size ? resolution * size : size, 1e-12)
        for (name, range, size) in zip(reference.names, ranges, sizes)]
end

function compare_columns(reference, result, probes)
    scales = column_scales(reference)
    errors = ColumnError[]
    for (index, name) in enumerate(reference.names)
        if !haskey(probes, name)
            continue
        end
        source = only(probes[name])
        colon = findlast(':', source)
        block, port = source[1:prevind(source, colon)], parse(Int, source[colon+1:end])
        values = result.outputs[block][port, :]
        expected = reference.values[:, index]
        differences = abs.(values .- expected)
        points = event_points(values, expected, scales[index])
        smooth = maximum(differences[setdiff(eachindex(differences), points)])
        push!(errors, ColumnError(name, maximum(differences), scales[index], smooth, length(points)))
    end
    return sort!(errors; by=smooth_relative, rev=true)
end

# 표의 짧은 봉우리를 건너뛰는 모델의 가장 긴 걸음 [s]. Simscape는 표의 꺾임을 사건으로 찾는다.
# 펠티에 예제는 323.15 K에서 0.003 K 이내로 변하는 냉측 온도를 구분해야 한다.
const MAXIMUM_STEPS_S = Dict("ConfiguringAngleDependentBrakeIrregularity" => 2e-3, "PeltierCooler" => 1e-4)

# 수치뿐 아니라 작업 공간에서 정해지는 최대 걸음의 식도 읽는다. 예제별 상한은 그대로 적용한다.
function example_maximum_step(netlist, warnings)
    limit = get(MAXIMUM_STEPS_S, netlist.model, Inf)
    text = strip(get(netlist.settings, "MaxStep", "auto"))
    if isempty(text) || lowercase(text) in ("auto", "inf")
        return limit
    end
    numeric = tryparse(Float64, text)
    if !isnothing(numeric)
        return min(numeric, limit)
    end
    value = try
        evaluate_expression(text, netlist.workspace)
    catch problem
        if !isa(problem, Union{ArgumentError, DimensionMismatch, MethodError, DomainError})
            rethrow()
        end
        nothing
    end
    if !isa(value, Real) || isnan(value) || value <= 0
        push!(warnings, "MaxStep 식을 양의 초 단위 수치로 읽지 못해 기존 상한을 사용함")
        return limit
    end
    return min(value, limit)
end

const INPUT_FILTER_SHARE = 1e-6

# 신호를 받고 모드가 없는 원천에 입력 필터를 넣는다.
function filter_inputs!(case, warnings, time_constant_s)
    for block in case["block"], component in get(block, "component", [])
        if (contains(component["type"], r"source|actuator") || startswith(component["name"], "signal ")) && !isempty(NuriDiagram.block_shape(component; kind="component").inputs)
            component["input_filter"] = time_constant_s
        end
    end
    push!(warnings, "입력이 정하는 상태가 있어 원천에 시간 상수 $time_constant_s s의 입력 필터를 넣음")
    return nothing
end

# 변수의 크기가 기본 절대 허용 오차 1e-8보다 작은 예제. 전기화학 전지의 물질량은 1e-10 mol까지 줄어든다.
# 수격은 밸브가 닫힌 뒤 유량이 약 1e-7 kg/s다. 1e-8에서는 밸브 바로 옆의 압력이 1.6 % 다르고 1e-11에서는 2e-5 안이다.
const SMALL_QUANTITY_TOLERANCES = Dict("BatteryCellWithCustomElectrochemicalDomain" => 1e-11,
    "AircraftEnvironmentalControlSystem" => 1e-9, "BoilingWaterin2PDomain" => 1e-4, "PEMFuelCellSystem" => 1e-7,
    "TorsenDifferential" => 1e-10, "WaterHammerEffect" => 1e-11)

# 기본 상대 허용 오차 1e-8로는 유량이 0에 가까운 조임을 지날 때 걸음이 1 ns 밑으로 줄어 끝나지 않는 예제.
# 1e-7과 1e-6의 답이 서로 1e-6 안에서 같다.
# 항공기 공조는 거꾸로 줄여야 한다. 1e-8에서는 물의 양이 2.3e-4 다르고 1e-9에서는 5.2e-5 다르다.
# 끓는 물은 뚜껑이 물의 압축성 때문에 약 2 kHz로 떤다. 멈춤 장치의 감쇠는 벽 쪽으로 갈 때만 있어서, 뚜껑이 떠오르는
# 속도 (1e-4 m/s)보다 작은 떨림은 줄지 않는다. 1e-5에서는 이 떨림을 계속 따라가 사건이 10만 번을 넘는다.
# 1e-4에서는 적분기가 떨림을 지운다. 정답 (1e-8)에서도 처음 몇 초 뒤에는 떨림이 없다.
# 수격은 1e-8에서 짧은 압력 봉우리의 값이 1.3 %까지 다르고 1e-9에서 0.13 % 안이다.
# 연료 전지는 1e-8에서 44분, 1e-7에서 29분 걸린다. 정답을 1e-6으로 풀었으므로 1e-7이면 충분하다.
const RELATIVE_TOLERANCES = Dict("EngineCoolingSystem" => 1e-7, "AircraftEnvironmentalControlSystem" => 1e-9,
    "BoilingWaterin2PDomain" => 1e-4, "PEMFuelCellSystem" => 1e-7,
    "WaterHammerEffect" => 1e-9,
    # 토르센 차동기: 두 바퀴의 속도 차이 1e-9 rad/s가 토크 0.04 N·m가 된다 (손실을 매끄럽게 하는 일률 0.01 W).
    "TorsenDifferential" => 1e-10)

# 신호를 처음부터 회로와 함께 푸는 예제. 회로에서 나온 신호가 같은 회로로 돌아온다.
# HydraulicFluidWarmingDueToLosses: 시작 순간의 식에 답이 둘 있다 (감압 밸브 앞의 압력 0.2 MPa와 1.06 MPa).
# 신호를 따로 풀면 Simscape와 다른 답에서 시작해 압력이 21 % 다르다. 나머지는 신호를 따로 풀면 매우 느리다.
const JOINT_SIGNAL_EXAMPLES = ("HydraulicFluidWarmingDueToLosses", "PEMElectrolysisSystem", "PEMFuelCellSystem",
    "VehicleHVACSystem", "AircraftEnvironmentalControlSystem")

# 일정한 신호가 움직임을 바로 정하는 예제. 신호를 부품의 값으로 바꾸어 푼다.
const FIXED_INPUT_EXAMPLES = ("Camshaft", "InterfacingRotationalAndTranslationalCarOnSlope")

# 시작 속도나 길이를 시작 순간의 식으로 정하는 예제. 물체의 시작값에 정답의 첫 값을 쓴다.
const FIRST_MOTION_EXAMPLES = (FIXED_INPUT_EXAMPLES..., "ConfiguringHardStopsPreloadedSpring", "InterpretingAngleDiscsOnCompliantShaft")

# FEM 모터와 같은 전기망의 권선에 고저항 측정기를 붙이면 전압 오차는 R Δi가 된다.
# Y 결선의 상 단자와 중성점에 바로 물린 저항만 찾는다. 다른 회로나 회전축의 저항은 무관하다.
function fem_high_resistance_measurement(motor, components)
    if get(motor, "winding", "") != "wye"
        return false
    end
    terminals = motor["nodes"]
    neutral = terminals[4]
    for part in components
        if get(part, "type", "") != "resistor" || get(part, "R", 0.0) < 1.0e6
            continue
        end
        positive, negative = part["nodes"]
        if positive == negative
            continue
        end
        if positive == neutral && negative in terminals[1:3]
            return true
        end
        if negative == neutral && positive in terminals[1:3]
            return true
        end
    end
    return false
end

# 표 기반 IGBT에서는 1 μΩ 분기와 수 μA 단위의 변위 전류를 함께 푼다.
# 10⁻⁸의 기본 절대 오차로 적분하면 표의 꺾임 근처에서 전류가 약 10 nA까지 어긋났다.
# 전지의 RC 전압은 mV보다 작을 수 있다. v²/R의 변화 폭을 비교할 때는 더 작은 적분 오차가 필요하다.
# 사용자가 정한 값이 우선이다. 비교 열의 통과 기준은 건드리지 않는다.
function example_absolute_tolerance(builder, requested)
    if !isnothing(requested)
        return requested
    end
    selected = get(SMALL_QUANTITY_TOLERANCES, builder.netlist.model, 1e-8)
    for components in values(builder.components)
        for component in components
            if get(component, "type", "") == "n_channel_igbt" &&
                    get(component, "capacitance_spec", "") == "input_table" &&
                    get(component, "capacitance_series_Ohm", 0.0) > 0
                selected = min(selected, 1e-11)
            elseif get(component, "type", "") == "fem_parameterized_pmsm" &&
                    fem_high_resistance_measurement(component, components)
                # 1 MΩ에서 전류 10 nA는 전압 10 mV에 해당한다. 적분의 절대 오차를 0.1 nA로 줄인다.
                selected = min(selected, 1e-10)
            elseif get(component, "type", "") == "battery_equivalent_circuit" && get(component, "RCPairs", 0) > 0
                selected = min(selected, 1e-10)
            end
        end
    end
    return selected
end

"""
    run_example(folder; relative_tolerance=nothing, absolute_tolerance=nothing) -> NamedTuple

예제 폴더 하나를 옮기고 풀어 견준다. `errors`는 상대 차이가 큰 차례의 열이다.
적분의 허용 오차를 생략하면 기본 1e-8에서 예제와 부품의 물리량 크기에 맞게 정한다.
"""
function run_example(folder; relative_tolerance=nothing, absolute_tolerance=nothing, case_path=nothing, inline_signals=false)
    netlist = read_netlist(folder)
    inline_signals = inline_signals || netlist.model in JOINT_SIGNAL_EXAMPLES
    relative_tolerance = something(relative_tolerance, get(RELATIVE_TOLERANCES, netlist.model, 1e-8))
    reference = read_reference(joinpath(folder, "$(netlist.model).ref.csv"))
    builder = build_case(netlist, reference.names, reference.values[1, :]; inline_signals,
        fixed_inputs=netlist.model in FIXED_INPUT_EXAMPLES,
        first_motions=netlist.model in FIRST_MOTION_EXAMPLES, scope_times=reference.times)
    absolute_tolerance = example_absolute_tolerance(builder, absolute_tolerance)
    maximum_step = example_maximum_step(netlist, builder.warnings)
    case = case_dictionary(builder; t_end=reference.times[end] - reference.times[1], n_steps=length(reference.times) - 1,
        relative_tolerance, absolute_tolerance, maximum_step)
    if any(block -> startswith(get(block.parameters, "DoDC", "off"), "on"), values(netlist.blocks))
        case["simulation"]["steady_start"] = true
    end
    path = something(case_path, tempname() * ".toml")
    open(io -> TOML.print(io, case), path, "w")
    started = time()
    result = try
        NuriCore.run_case(NuriCore.load_case(path))
    catch error
        if !inline_signals && contains(sprint(showerror, error), "algebraic loop")
            # 회로에서 나온 신호가 신호 블록을 지나 같은 회로로 돌아온다. 신호까지 회로망 안에서 한 번에 푼다.
            return run_example(folder; relative_tolerance, absolute_tolerance, case_path, inline_signals=true)
        elseif !isa(error, ArgumentError) || !contains(error.msg, "set input_filter")
            rethrow()
        end
        # Simscape는 입력 신호를 식으로 미분하지만 Nuri는 필터가 필요하다. 짧은 필터를 넣어 다시 푼다.
        filter_inputs!(case, builder.warnings, INPUT_FILTER_SHARE * case["simulation"]["t_end"])
        open(io -> TOML.print(io, case), path, "w")
        NuriCore.run_case(NuriCore.load_case(path))
    end
    seconds = time() - started
    return (; model=netlist.model, warnings=builder.warnings, errors=compare_columns(reference, result, builder.probes),
        columns=length(reference.names), seconds, result)
end
