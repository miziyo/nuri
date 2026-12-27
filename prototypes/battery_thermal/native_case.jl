# Nuri system 케이스를 복사해 실제 전지의 전류와 상태에서 발열을 읽는다.
# 원래의 포트, 회로 방정식, 연결, 파일은 변경하지 않는다.
module NativeModule

using TOML
using NuriCore
using NuriSystem
import NuriNetwork as Net
include("module_case.jl")
using .ModuleThermal

export cell_power_trace, native_module_case, convert_native

# 관찰 부품은 마지막에 붙는다. 새 보존 포트나 상태, 방정식은 없고 읽기 전용 출력만 갖는다.
const CellModel = Union{Net.BatteryEquivalentCircuit, Net.SystemLevelBattery, Net.HeatedBattery,
    Net.TableBattery, Net.BatterySingleParticle}

struct HeatObservation{C <: CellModel} <: Net.Component
    cell::C
    location::Net.LocalView
end
Net.port_domains(::HeatObservation) = ()
Net.component_outputs(::HeatObservation) = 2
Net.evaluate!(residual, jacobian, ::HeatObservation, view, point, mode) = nothing

# 네 종류의 전지에서 전류 보고 방향을 충전이 양수가 되도록 통일한다.
function observe_cell(cell::Net.BatteryEquivalentCircuit, location, point)
    current_A = Net.internal(point, location, 1)
    soc, temp_K, hysteresis, _ = Net.battery_state_values(cell, location, point)
    voltage_V = Net.battery_open_circuit_voltage(cell, soc, temp_K, hysteresis, current_A)
    rc_V = [Net.state(point, location, 1 + i) for i in 1:cell.rc_pairs]
    heat_W = Net.battery_heat_generation_W(cell, current_A, soc, temp_K, voltage_V, rc_V)
    return heat_W, current_A
end

function observe_cell(cell::Net.SystemLevelBattery, location, point)
    current_A = Net.internal(point, location, 1)
    return current_A^2 * cell.internal_resistance_Ohm, current_A
end

function observe_cell(cell::Net.HeatedBattery, location, point)
    return observe_cell(cell.battery, location, point)
end

function observe_cell(cell::Net.TableBattery, location, point)
    # 이 부품은 방전이 양수다. 저항 표는 부품의 부호로 고르고 보고할 때만 뒤집는다.
    discharge_A = Net.internal(point, location, 1)
    soc = Net.state(point, location, 1) / cell.capacity_C
    resistance_Ohm = Net.table_battery_series_resistance_Ohm(cell, soc, discharge_A)
    heat_W = discharge_A^2 * resistance_Ohm
    for i in eachindex(cell.rc_resistances_Ohm)
        rc_Ohm = Net.table_battery_value(cell, cell.rc_resistances_Ohm[i], soc)
        heat_W += Net.state(point, location, 1 + i)^2 / rc_Ohm
    end
    if cell.self_discharge_conductance_S > 0
        open_circuit_V = Net.table_battery_value(cell, cell.open_circuit_voltages_V, soc)
        heat_W += cell.self_discharge_conductance_S * open_circuit_V^2
    end
    return heat_W, -discharge_A
end

function observe_cell(cell::Net.BatterySingleParticle, location, point)
    current_A = Net.internal(point, location, 1)
    # 단일 입자 부품의 비가역 발열은 전류가 0이면 양 모드 모두 0이다.
    if current_A == 0
        return 0.0, current_A
    end
    states = Net.bsp_local_states(cell, location, point)
    direction = Net.settled_mode(cell, location, point, 0)
    terms = Net.battery_single_particle_terms(cell, states, current_A, direction)
    return terms.heat_W, current_A
end

function Net.component_outputs!(y, meter::HeatObservation, view, point, mode)
    heat_W, current_A = observe_cell(meter.cell, meter.location, point)
    y[view.outputs[1]] = heat_W
    y[view.outputs[2]] = current_A
    return nothing
end

function checked_meter(; meter)
    if !(meter isa HeatObservation)
        throw(ArgumentError("전지 계측은 변환기가 계산한 위치만 사용합니다."))
    end
    return meter
end

# 배치 편집기와 변환기를 같은 Julia에서 읽어도 서로의 관찰 부품을 만들지 않는다.
# 등록 키는 모듈을 읽을 때 한 번만 만든다. 원본이나 출력 TOML에는 저장하지 않는다.
const OBSERVER = string(gensym(:module_thermal_internal_observer))
Net.register_network_component!(OBSERVER, checked_meter, (; meter=:meter))

function observed_case(original, block_name)
    if original.solver != "system"
        throw(ArgumentError("1D 입력의 case.solver는 system이어야 합니다."))
    end
    copy_case = deepcopy(original)
    candidates = [item for item in copy_case.params["block"] if item["name"] == block_name]
    if length(candidates) != 1 || only(candidates)["type"] ∉ ("electrical_network", "physical_network")
        throw(ArgumentError("전지를 담은 회로망 블록 이름을 지정하세요."))
    end
    entry = only(candidates)
    network = Net.physical_network_from_params(entry)
    ids = String[]
    for (index, component) in enumerate(network.components)
        if component isa CellModel
            name = network.names[index]
            if component isa Net.HeatedBattery
                name = chopsuffix(name, "/cell")
            end
            push!(ids, name)
            meter = HeatObservation(component, network.views[index])
            observation = Dict{String, Any}("name" => "__cell_heat_$(index)", "type" => OBSERVER,
                "nodes" => String[], "meter" => meter)
            push!(entry["component"], observation)
        end
    end
    if isempty(ids)
        throw(ArgumentError("$(block_name)에서 지원하는 전지를 찾지 못했습니다."))
    end
    if !allunique(ids)
        throw(ArgumentError("회로망의 전지 이름이 중복됩니다."))
    end
    # 새 회로의 절점·상태·출력 위치가 하나라도 옮겨졌으면 잘못된 부품을 읽지 않는다.
    extended = Net.physical_network_from_params(entry)
    for i in eachindex(network.views)
        before = network.views[i]
        after = extended.views[i]
        if before.internals != after.internals || before.states != after.states || before.nodes != after.nodes ||
                before.inputs != after.inputs || before.outputs != after.outputs || network.names[i] != extended.names[i]
            throw(ArgumentError("계측 중 기존 부품의 상태 또는 연결 위치가 달라졌습니다."))
        end
    end
    return copy_case, ids, network.output_count
end

"""
    cell_power_trace(original, block_name)

Nuri 1D 회로에서 셀별 발열 [W]과 전류 [A, 충전이 양수]를 기록한다.
등가회로의 Q = I²R₀ + Σ vₖ²/Rₖ + g_sd U² + IT ∂U/∂T 중 각 모델에 적용되는 항을 쓴다.
단일 입자는 자체 과전압과 전류에서 얻은 비가역 발열을 쓴다.
기존 전지의 온도 설정, 전류 방향별 표, 분극 상태와 가역 발열 설정을 그대로 따른다.
"""
function cell_power_trace(original, block_name)
    copy_case, ids, previous = observed_case(original, block_name)
    result = NuriSystem.run_system_case(copy_case)
    values = result.outputs[block_name]
    power = Dict{String, Vector{Float64}}()
    current = Dict{String, Vector{Float64}}()
    for (index, name) in enumerate(ids)
        power[name] = values[previous + 2 * index - 1, :]
        current[name] = values[previous + 2 * index, :]
        if !all(isfinite, power[name]) || !all(isfinite, current[name])
            throw(ArgumentError("셀 $(name)의 계산값을 확인하세요."))
        end
    end
    return (; ids, time_s=result.t, power_W=power, current_A=current, previous=values[1:previous, :])
end

function selected_power(times, heat, selection)
    if selection == "last"
        return last(heat)
    elseif selection == "mean"
        if length(times) < 2 || any(diff(times) .<= 0)
            throw(ArgumentError("시간 평균에는 증가하는 표본 시각이 필요합니다."))
        end
        energy_J = sum(diff(times) .* (heat[2:end] .+ heat[1:end-1])) / 2
        return energy_J / (last(times) - first(times))
    end
    throw(ArgumentError("발열 방식은 last 또는 mean 중에서 선택하세요."))
end

"""
    native_module_case(original, layout; selection="mean", spacing_m=0.004)

기존 1D 입출력을 유지하고 셀 발열로 3D 정상 열전도 케이스를 만든다.
columns를 주면 회로에 적힌 전지 차례로 한 줄씩 놓는다. 명시한 셀 위치와 동시에 쓸 수 없다.
시간 평균 Q̅ = ∫Q dt / Δt는 저장 시점 사이에서 사다리꼴 적분한다. 마지막 표본도 선택할 수 있다.
"""
function native_module_case(original, layout; selection="mean", spacing_m=0.004)
    if !haskey(layout, "block") || haskey(layout, "cell") == haskey(layout, "columns")
        throw(ArgumentError("thermal_layout에 block과 한 줄의 셀 수 columns 또는 셀별 id, slot을 지정하세요."))
    end
    geometry = deepcopy(layout)
    group = pop!(geometry, "block")
    trace = cell_power_trace(original, group)
    if haskey(geometry, "columns")
        columns = pop!(geometry, "columns")
        if !(columns isa Int) || columns < 1
            throw(ArgumentError("자동 배치의 열 수는 양의 정수여야 합니다."))
        end
        cells = Dict{String, Any}[]
        for (index, name) in enumerate(trace.ids)
            slot = [mod1(index, columns), cld(index, columns)]
            push!(cells, Dict{String, Any}("id" => name, "slot" => slot))
        end
    else
        cells = pop!(geometry, "cell")
    end
    if !(cells isa AbstractVector) || !all(item -> item isa AbstractDict && haskey(item, "id"), cells)
        throw(ArgumentError("셀 이름 id가 있는 배치표가 필요합니다."))
    end
    ids = [item["id"] for item in cells]
    if !allunique(ids) || Set(ids) != Set(keys(trace.power_W))
        throw(ArgumentError("배치표에 회로망의 모든 전지 이름을 한 번씩 지정하세요."))
    end
    for cell in cells
        if haskey(cell, "heat_W") || haskey(cell, "resistance_Ohm")
            throw(ArgumentError("1D 연결 모드에서는 배치표에 발열이나 저항을 중복 입력하지 마세요."))
        end
        cell["heat_W"] = selected_power(trace.time_s, trace.power_W[cell["id"]], selection)
    end
    generated, powers = module_case(Dict("module" => geometry, "cell" => cells); spacing_m=spacing_m)
    return (; generated, powers, trace)
end

"""
    convert_native(source, target; layout_file=nothing, selection="mean", spacing_m=0.004)

Nuri system TOML을 읽고 [thermal_layout]의 배치와 셀 발열 q = Q̅/V를 사용해 3D TOML을 쓴다.
배치는 같은 파일 또는 별도의 TOML에서 읽는다. 기존 파일은 덮어쓰지 않는다.
"""
function convert_native(source, target; layout_file=nothing, selection="mean", spacing_m=0.004)
    if ispath(target)
        throw(ArgumentError("새 출력 파일 이름을 지정하세요."))
    end
    original = NuriCore.load_case(source)
    data = layout_file === nothing ? original.params : TOML.parsefile(layout_file)
    if !haskey(data, "thermal_layout")
        throw(ArgumentError("[thermal_layout]에 치수와 위치를 지정하거나 배치 파일을 추가하세요."))
    end
    run = native_module_case(original, data["thermal_layout"]; selection=selection, spacing_m=spacing_m)
    open(target, "w") do output
        TOML.print(output, run.generated; sorted=true)
    end
    return run
end

end

if abspath(PROGRAM_FILE) == @__FILE__
    if length(ARGS) ∉ 2:5
        error("native_case.jl 1D.toml 3D.toml [격자간격_m] [mean 또는 last] [배치.toml]")
    end
    amount = length(ARGS) > 2 ? parse(Float64, ARGS[3]) : 0.004
    selection = length(ARGS) > 3 ? ARGS[4] : "mean"
    layout = length(ARGS) > 4 ? ARGS[5] : nothing
    converted = NativeModule.convert_native(ARGS[1], ARGS[2]; spacing_m=amount, selection=selection, layout_file=layout)
    for name in sort(collect(keys(converted.powers)))
        println(name, " ", converted.powers[name], " W, ", last(converted.trace.current_A[name]), " A")
    end
    println("총 발열 ", sum(values(converted.powers)), " W")
end
