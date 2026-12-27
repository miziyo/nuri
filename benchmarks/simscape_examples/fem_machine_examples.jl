# 모터의 비활성 탭에도 예시 표가 남아 있다. 선택한 부품의 축과 표만 함께 옮긴다.
const FEM_MACHINE_LIBRARY = "ee_lib/Electromechanical/Permanent Magnet/FEM-Parameterized PMSM"

function fem_input(netlist, block, key)
    if !haskey(block.parameters, key)
        throw(UnsupportedBlock(block.path, "FEM 모터에 필요한 $key 항목이 없습니다"))
    end
    result = physical_value(netlist, block, block.parameters[key])
    if isnothing(result.value)
        throw(UnsupportedBlock(block.path, "FEM 모터의 $key 값을 읽을 수 없습니다"))
    end
    return result
end

function fem_number(netlist, block, key)
    value = fem_input(netlist, block, key).value
    if !isa(value, Float64) || !isfinite(value)
        throw(UnsupportedBlock(block.path, "FEM 모터의 $key 값은 유한한 수여야 합니다"))
    end
    return value
end

function fem_axis(netlist, block, key)
    value = fem_input(netlist, block, key).value
    if !isa(value, Matrix) || 1 ∉ size(value) || !all(isfinite, value)
        throw(UnsupportedBlock(block.path, "FEM 모터의 $key 축은 유한한 벡터여야 합니다"))
    end
    return vec(value)
end

# TOML의 가장 바깥 배열이 첫 번째 축이다. CSV를 읽을 때의 열 우선 순서와 구분한다.
fem_nested(values::AbstractVector) = collect(values)
function fem_nested(values::AbstractArray)
    return [fem_nested(selectdim(values, 1, index)) for index in axes(values, 1)]
end

function fem_table(netlist, block, key, dims)
    value = fem_input(netlist, block, key).value
    if !isa(value, AbstractArray) || size(value) != dims || !all(isfinite, value)
        throw(UnsupportedBlock(block.path, "FEM 모터의 $key 표에 유한한 값과 크기 $dims 가 필요합니다"))
    end
    return fem_nested(value)
end

function fem_derivative_data!(params, netlist, block)
    params["parameterization"] = "derivative_3d"
    params["pole_pairs"] = fem_number(netlist, block, "N")
    params["d_currents_A"] = fem_axis(netlist, block, "idVec")
    params["q_currents_A"] = fem_axis(netlist, block, "iqVec")
    params["angles_deg"] = rad2deg.(fem_axis(netlist, block, "xVec"))
    dims = (length(params["d_currents_A"]), length(params["q_currents_A"]), length(params["angles_deg"]))
    params["a_slope_table_H"] = fem_table(netlist, block, "dfluxAdiaMatrix3D", dims)
    params["b_slope_table_H"] = fem_table(netlist, block, "dfluxAdibMatrix3D", dims)
    params["c_slope_table_H"] = fem_table(netlist, block, "dfluxAdicMatrix3D", dims)
    params["angle_slope_table_Wb_rad"] = fem_table(netlist, block, "dfluxAdxMatrix3D", dims)
    params["torque_table_N_m"] = fem_table(netlist, block, "TorqueMatrix3D", dims)
    return nothing
end

# (I, β, θ)에서 A상 쇄교자속 λ_A [Wb]와 토크 [N·m]를 받는다.
function fem_polar_data!(params, netlist, block)
    if fem_input(netlist, block, "param_dq0").value != "Apolar"
        throw(UnsupportedBlock(block.path, "A상 극좌표 표가 아닌 FEM 자속 설정"))
    end
    if fem_input(netlist, block, "expose_neutral_port").value != "yes"
        throw(UnsupportedBlock(block.path, "중성점이 드러나지 않은 FEM 모터"))
    end
    rule = fem_input(netlist, block, "parks_type").value
    if rule == "QleadsD_AphaseToQaxis"
        params["park_rule"] = "q_lead_a_q"
    elseif rule == "QleadsD_AphaseToDaxis"
        params["park_rule"] = "q_lead_a_d"
    else
        throw(UnsupportedBlock(block.path, "FEM 모터에서 지원하지 않는 Park 변환 $rule"))
    end
    params["parameterization"] = "flux_a_polar"
    params["pole_pairs"] = fem_number(netlist, block, "nPolePairs")
    params["zero_inductance_H"] = fem_number(netlist, block, "L0")
    params["current_magnitudes_A"] = fem_axis(netlist, block, "magVec2")
    params["current_advances_deg"] = rad2deg.(fem_axis(netlist, block, "betaVec2"))
    params["angles_deg"] = rad2deg.(fem_axis(netlist, block, "xVec2"))
    dims = (length(params["current_magnitudes_A"]), length(params["current_advances_deg"]), length(params["angles_deg"]))
    params["a_flux_table_Wb"] = fem_table(netlist, block, "fluxA_IBX", dims)
    params["torque_table_N_m"] = fem_table(netlist, block, "Torque_IBX", dims)
    return nothing
end

function fem_iron_data!(params, netlist, block)
    losses = fem_input(netlist, block, "loss_param").value
    if losses == "none"
        params["iron_loss"] = "none"
    elseif losses == "empirical"
        params["iron_loss"] = "empirical"
        params["open_circuit_losses_W"] = fem_axis(netlist, block, "losses_oc")
        params["short_circuit_losses_W"] = fem_axis(netlist, block, "losses_sc")
        params["reference_frequency_Hz"] = fem_number(netlist, block, "f_losses")
        params["short_circuit_current_A"] = fem_number(netlist, block, "Isc_losses")
    elseif losses == "tabulated" && params["parameterization"] == "flux_a_polar"
        params["iron_loss"] = "coefficients"
        dims = (length(params["current_magnitudes_A"]), length(params["current_advances_deg"]))
        coefficients = Dict{String, Any}()
        for part in ("rotor", "stator")
            coefficients[part * "_hysteresis"] = fem_table(netlist, block, part * "LossCoeff_k_h_IB", dims)
            coefficients[part * "_eddy"] = fem_table(netlist, block, part * "LossCoeff_k_J_IB", dims)
            coefficients[part * "_excess"] = fem_table(netlist, block, part * "LossCoeff_k_ex_IB", dims)
        end
        params["loss_coefficient_tables"] = coefficients
    else
        throw(UnsupportedBlock(block.path, "FEM 모터에서 지원하지 않는 철손 설정 $losses"))
    end
    return nothing
end

function fem_initial_data!(params, netlist, block)
    # 영상 전류 0인 초기 정지 전류만 옮긴다. 다른 전류는 임의의 Park 규칙으로 계산하지 않는다.
    for key in ("i_d", "i_q")
        target = fem_input(netlist, block, key)
        if target.target != :on || target.value != 0
            throw(UnsupportedBlock(block.path, "FEM 모터의 d축과 q축 초기 전류는 둘 다 0 A여야 합니다"))
        end
    end
    params["initial_currents_A"] = zeros(3)
    for key in ("angular_position", "angular_velocity")
        if fem_input(netlist, block, key).target != :on
            throw(UnsupportedBlock(block.path, "FEM 모터의 $key 초기 목표가 필요합니다"))
        end
    end
    params["initial_angle_rad"] = fem_number(netlist, block, "angular_position")
    start_speed = fem_number(netlist, block, "angular_velocity")
    if params["inertia_kg_m2"] > 0
        params["initial_speed_rad_s"] = start_speed
    end
    for (key, text) in block.parameters
        if key ∉ ("i_d", "i_q", "angular_position", "angular_velocity") && contains(text, "(specify on")
            throw(UnsupportedBlock(block.path, "FEM 모터의 초기 목표 $key 는 아직 옮기지 못합니다"))
        end
    end
    return nothing
end

# 관성이 없는 회전자는 초기 속도를 저장하지 않는다. 축에 직접 연결된 상수 속도원만 검증한다.
function fem_check_start!(warnings, netlist, block, params, nodes, components)
    if params["inertia_kg_m2"] != 0
        return
    end
    target = fem_number(netlist, block, "angular_velocity")
    shaft = nodes[5:6]
    if shaft[1] != shaft[2]
        for source in components
            if source.params["type"] != "controlled_angular_velocity_source"
                continue
            end
            speeds = get(source.params, "input_values", nothing)
            if isnothing(speeds) || length(speeds) != 1
                continue
            end
            if source.nodes == shaft
                drive = only(speeds)
            elseif source.nodes == reverse(shaft)
                drive = -only(speeds)
            else
                continue
            end
            if isapprox(drive, target; rtol=8eps(Float64), atol=0.0)
                return
            end
        end
    end
    push!(warnings, "$(block.path): 관성이 0이므로 초기 축 속도는 외부 회로가 정합니다. 목표 $(target) rad/s와의 일치를 확인하세요")
end

function fem_verify_shafts!(builder, groups, placed)
    motors = [part for part in placed if part.params["type"] == "fem_parameterized_pmsm" && part.params["inertia_kg_m2"] == 0]
    if isempty(motors)
        return
    end
    sources = [(; params=part.params, nodes=group_root.(Ref(groups), part.nodes))
        for part in placed if part.params["type"] == "controlled_angular_velocity_source"]
    for motor in motors
        block = builder.netlist.blocks[motor.path]
        nodes = group_root.(Ref(groups), motor.nodes)
        fem_check_start!(builder.warnings, builder.netlist, block, motor.params, nodes, sources)
    end
end

function fem_example_parameters(netlist, block)
    params = Dict{String, Any}("type" => "fem_parameterized_pmsm")
    component = get(block.parameters, "#ssc", "")
    if component == "ee.electromech.pmsm.fem_motor.fem_motor_dq0"
        winding = fem_input(netlist, block, "winding_type_dq0").value
        fem_polar_data!(params, netlist, block)
    elseif component == "ee.electromech.pmsm.fem_motor.fem_motor_3D"
        winding = fem_input(netlist, block, "winding_type").value
        fem_derivative_data!(params, netlist, block)
    else
        throw(UnsupportedBlock(block.path, "FEM 모터의 표 설정 $component 을 옮기지 못했습니다"))
    end
    if winding != "wye" || first.(block.ports) != ["L1", "L2", "L3", "L4", "R1", "R2"]
        throw(UnsupportedBlock(block.path, "FEM 모터에서 중성점 단자가 있는 Y 결선만 지원합니다"))
    end
    method = fem_input(netlist, block, "interp_method").value
    if method ∉ ("linear", "smooth")
        throw(UnsupportedBlock(block.path, "FEM 모터의 보간법 $method 을 옮기지 못했습니다"))
    end
    params["interpolation"] = method
    params["winding"] = winding
    params["resistance_Ohm"] = fem_number(netlist, block, "Rs")
    params["damping_N_m_s_rad"] = fem_number(netlist, block, "lam")
    params["inertia_kg_m2"] = fem_number(netlist, block, "Inertia")
    fem_iron_data!(params, netlist, block)
    fem_initial_data!(params, netlist, block)
    params["instrumented"] = true
    return params
end

# 전기 토크는 부하로 나가는 방향이다. 축으로 들어오는 토크나 철손 전 토크와 구분한다.
function register_fem_outputs!(builder, component, network, first_output, columns)
    if length(component.shape.outputs) != 8
        throw(UnsupportedBlock(component.path, "FEM 모터의 계측 출력 수가 다릅니다"))
    end
    names = ["i_a|A", "i_b|A", "i_c|A", "electrical_torque|N*m", "", "", "angular_position|rad", "angular_velocity|rad/s"]
    if component.params["iron_loss"] == "empirical"
        names[5] = "Vm_losses|W"
        names[6] = "Vd_losses|W"
    elseif component.params["iron_loss"] == "coefficients"
        names[5] = "iron_losses_rotor|W"
        names[6] = "iron_losses_stator|W"
    end
    relative_path = last(split(component.path, '/'; limit=2))
    for (index, name) in enumerate(names)
        column = "$relative_path|$name"
        if !isempty(name) && column in columns
            builder.probes[column] = ["$network:$(first_output + index)"]
        end
    end
    return nothing
end
