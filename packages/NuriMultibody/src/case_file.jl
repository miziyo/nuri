# 케이스 파일 (TOML)의 [[element]] 목록으로 기구를 만들고, 블록 종류와 솔버를 등록한다.
# 값은 SI 단위다 (길이 [m], 각 [rad], 질량 [kg], 밀도 [kg/m³]).

import NuriCore
import NuriODE

const ELEMENT_KEYS = Dict(
    "rigid_transform" => ("type", "name", "base", "translation", "rotation_axis", "rotation_angle"),
    "weld" => ("type", "name", "base"),
    "solid" => ("type", "name", "frame", "shape", "dimensions", "radius", "length", "density", "mass",
        "center_of_mass", "moments", "products", "color"),
    "revolute" => ("type", "name", "base", "follower", "angle0", "rate0", "priority", "torque_input"),
    "prismatic" => ("type", "name", "base", "follower", "position0", "velocity0", "priority", "force_input"),
    "spherical" => ("type", "name", "base", "follower", "quaternion0", "axis0", "angle0", "rate0", "priority"),
)

function element_value(element, key)
    if !haskey(element, key)
        throw(ArgumentError("element $(get(element, "name", "?")) missing key $key"))
    end
    return element[key]
end

function checked_element_keys(element)
    kind = element_value(element, "type")
    if !haskey(ELEMENT_KEYS, kind)
        throw(ArgumentError("unknown element type $kind; available: $(join(sort!(collect(keys(ELEMENT_KEYS))), ", "))"))
    end
    allowed = ELEMENT_KEYS[kind]
    for key in keys(element)
        if key ∉ allowed
            throw(ArgumentError("element $(get(element, "name", "?")) unknown key $key; available: $(join(allowed, ", "))"))
        end
    end
    return kind
end

function frame_by_name(frames, name)
    if !haskey(frames, name)
        throw(ArgumentError("unknown frame $name; define it before use"))
    end
    return frames[name]
end

function element_priority(element)
    text = get(element, "priority", "high")
    if text == "high"
        return :high
    end
    if text == "low"
        return :low
    end
    throw(ArgumentError("priority must be \"high\" or \"low\""))
end

function element_solid(element)
    shape = element_value(element, "shape")
    name = element_value(element, "name")
    color = get(element, "color", [0.6, 0.6, 0.8])
    if shape == "custom"
        return custom_solid(; mass_kg=element_value(element, "mass"),
            center_of_mass_m=get(element, "center_of_mass", zeros(3)),
            moments_kg_m2=element_value(element, "moments"),
            products_kg_m2=get(element, "products", zeros(3)), name=name, color=color)
    end
    if shape == "brick"
        geometry = Brick(element_value(element, "dimensions"))
    elseif shape == "cylinder"
        geometry = Cylinder(element_value(element, "radius"), element_value(element, "length"))
    elseif shape == "sphere"
        geometry = Sphere(element_value(element, "radius"))
    else
        throw(ArgumentError("unknown solid shape $shape; available: brick, cylinder, sphere, custom"))
    end
    return Solid(geometry; density_kg_m3=get(element, "density", 1000.0), mass_kg=get(element, "mass", nothing),
        name=name, color=color)
end

function element_joint_follower(frames, element)
    if haskey(element, "follower")
        return frame_by_name(frames, element["follower"])
    end
    return nothing
end

"""
    mechanism_from_elements(elements; gravity_m_s2=[0.0, 0.0, -9.80665]) -> Mechanism

케이스 파일의 요소 목록을 차례로 블록으로 붙인다. 프레임 이름 "world"는 World Frame이다.
Rigid Transform·Weld·나무 관절은 `name`으로 새 프레임을 만들고, 잘린 관절 (`follower` 있음)은 고리를 닫는다.

| type | 키 |
|---|---|
| rigid_transform | base, translation [m], rotation_axis, rotation_angle [rad] |
| weld | base |
| solid | frame, shape (brick·cylinder·sphere·custom), dimensions·radius·length [m], density [kg/m³] 또는 mass [kg], custom: mass, center_of_mass, moments, products [kg·m²], color |
| revolute | base, follower, angle0 [rad], rate0 [rad/s], priority, torque_input |
| prismatic | base, follower, position0 [m], velocity0 [m/s], priority, force_input |
| spherical | base, follower, quaternion0 또는 axis0·angle0, rate0 [rad/s] (3개), priority |
"""
function mechanism_from_elements(elements; gravity_m_s2=[0.0, 0.0, -9.80665])
    mechanism = Mechanism(; gravity_m_s2=gravity_m_s2)
    frames = Dict{String, FrameId}("world" => world_frame(mechanism))
    for element in elements
        kind = checked_element_keys(element)
        name = element_value(element, "name")
        if kind != "solid" && !haskey(element, "follower") && haskey(frames, name)
            throw(ArgumentError("duplicate frame name $name"))
        end
        if kind == "rigid_transform"
            rotation = Matrix{Float64}(I, 3, 3)
            if haskey(element, "rotation_axis")
                rotation = axis_angle_rotation(element["rotation_axis"], element_value(element, "rotation_angle"))
            end
            frames[name] = rigid_transform!(mechanism, frame_by_name(frames, element_value(element, "base"));
                rotation=rotation, translation_m=get(element, "translation", zeros(3)), name=name)
        elseif kind == "weld"
            frames[name] = weld!(mechanism, frame_by_name(frames, element_value(element, "base")); name=name)
        elseif kind == "solid"
            add_solid!(mechanism, frame_by_name(frames, element_value(element, "frame")), element_solid(element))
        else
            base = frame_by_name(frames, element_value(element, "base"))
            follower = element_joint_follower(frames, element)
            priority = element_priority(element)
            if kind == "revolute"
                joint = Revolute(; name=name, angle0_rad=get(element, "angle0", 0.0), rate0_rad_s=get(element, "rate0", 0.0),
                    priority=priority, torque_input=get(element, "torque_input", false))
            elseif kind == "prismatic"
                joint = Prismatic(; name=name, position0_m=get(element, "position0", 0.0),
                    velocity0_m_s=get(element, "velocity0", 0.0), priority=priority,
                    force_input=get(element, "force_input", false))
            else
                quaternion0 = get(element, "quaternion0", [1.0, 0.0, 0.0, 0.0])
                if haskey(element, "axis0")
                    quaternion0 = quaternion_from_axis_angle(element["axis0"], element_value(element, "angle0"))
                end
                joint = Spherical(; name=name, quaternion0=quaternion0, rate0_rad_s=get(element, "rate0", zeros(3)),
                    priority=priority)
            end
            new_frame = add_joint!(mechanism, joint, base; follower=follower)
            if follower === nothing
                frames[name] = new_frame
            end
        end
    end
    return mechanism
end

"""
    multibody_block_from_params(params) -> MultibodyMechanism

시스템 케이스의 `type = "multibody"` 블록을 만든다. 키: `gravity` (3개, 기본 [0, 0, −9.80665]),
`stabilization_rate` [1/s] (기본 20), `[[block.element]]` 요소 목록.
"""
function multibody_block_from_params(params)
    allowed = ("name", "type", "gravity", "stabilization_rate", "element")
    for key in keys(params)
        if key ∉ allowed
            throw(ArgumentError("unknown parameter $key; available: $(join(allowed, ", "))"))
        end
    end
    mechanism = mechanism_from_elements(get(params, "element", Any[]);
        gravity_m_s2=get(params, "gravity", [0.0, 0.0, -9.80665]))
    return MultibodyMechanism(mechanism; stabilization_rate_1_s=get(params, "stabilization_rate", 20.0))
end

"""
    MultibodyCaseResult

`multibody` 솔버의 결과다. 기록 시각, 상태 궤적 (열마다 x = [q; v]), 출력 이름, 블록을 담는다.
"""
struct MultibodyCaseResult
    t::Vector{Float64}
    states::Matrix{Float64}
    residuals::Vector{Float64}
    block::MultibodyMechanism
    motion_csv::Union{Nothing, String}
end

"""
    run_multibody_case(case) -> MultibodyCaseResult

`solver = "multibody"` 케이스를 푼다.

- `[mechanism]`: gravity, stabilization_rate.
- `[[element]]`: `mechanism_from_elements`의 요소 목록.
- `[simulation]`: t_end [s], n_steps (기록 간격 수), relative_tolerance, absolute_tolerance (Dormand–Prince).
- `[inputs]`: 구동 관절 이름 → 일정 토크 [N·m] 또는 힘 [N] (생략하면 0).
- `[export]`: motion_csv (viewer용 물체 자세 CSV 경로, 현재 작업 폴더 기준).
"""
function run_multibody_case(case::NuriCore.Case)
    mechanism_params = get(case.params, "mechanism", Dict{String, Any}())
    block_params = Dict{String, Any}("element" => get(case.params, "element", Any[]))
    for key in ("gravity", "stabilization_rate")
        if haskey(mechanism_params, key)
            block_params[key] = mechanism_params[key]
        end
    end
    block = multibody_block_from_params(block_params)
    simulation = case.params["simulation"]
    method = NuriODE.DormandPrince(; relative_tolerance=get(simulation, "relative_tolerance", 1e-8),
        absolute_tolerance=get(simulation, "absolute_tolerance", 1e-10))

    # 구동 관절마다 일정 입력 블록을 잇는다.
    system = NuriSystem.BlockSystem()
    NuriSystem.add_block!(system, "mechanism", block)
    input_values = get(case.params, "inputs", Dict{String, Any}())
    model = block.model
    for name in keys(input_values)
        joint_index(model, name)
    end
    for (body, input_range) in zip(model.actuated_bodies, model.input_ranges)
        joint_name = model.joints[body].name
        values = get(input_values, joint_name, zeros(length(input_range)))
        if length(input_range) == 1 && values isa Real
            values = [values]
        end
        for (local_index, port) in enumerate(input_range)
            source_name = "input_$(joint_name)_$(local_index)"
            NuriSystem.add_block!(system, source_name, NuriSystem.Constant(Float64(values[local_index])))
            NuriSystem.connect!(system, (source_name, 1), ("mechanism", port))
        end
    end
    result = NuriSystem.simulate(system, method; t_end=simulation["t_end"], n_steps=simulation["n_steps"])
    outputs = result.outputs["mechanism"]
    state_count = model.n_positions + model.n_velocities
    states = outputs[1:state_count, :]
    residuals = outputs[state_count + 1, :]

    motion_csv = nothing
    export_params = get(case.params, "export", Dict{String, Any}())
    if haskey(export_params, "motion_csv")
        motion_csv = export_params["motion_csv"]
        write_motion_csv(motion_csv, model, result.t, states)
        write_shapes_json(replace(motion_csv, r"\.csv$" => "") * ".shapes.json", model)
    end
    return MultibodyCaseResult(result.t, states, residuals, block, motion_csv)
end

function multibody_summary(result::MultibodyCaseResult)
    model = result.block.model
    names = output_names(result.block)
    final_state = result.states[:, end]
    lines = ["Bodies: $(length(model.joints))", "Loop constraint rows: $(length(model.active_rows))",
        "Final time [s]: $(result.t[end])"]
    for index in eachindex(final_state)
        push!(lines, "$(names[index]) = $(final_state[index])")
    end
    push!(lines, "max constraint_residual = $(maximum(result.residuals))")
    push!(lines, "total energy change [J] = $(total_energy_change_J(model, result.states))")
    if result.motion_csv !== nothing
        push!(lines, "motion_csv = $(result.motion_csv)")
    end
    return join(lines, "\n")
end

function total_energy_change_J(model::MultibodyModel, states::AbstractMatrix)
    energy0_J = kinetic_energy_J(model, states[:, 1]) + potential_energy_J(model, states[:, 1])
    energy_end_J = kinetic_energy_J(model, states[:, end]) + potential_energy_J(model, states[:, end])
    return energy_end_J - energy0_J
end
