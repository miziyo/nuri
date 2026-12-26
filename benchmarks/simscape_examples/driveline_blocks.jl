# Simscape Driveline 블록의 선택값과 포트 차례를 Nuri 부품에 맞춘다. 이름이나 값이 1:1로 맞지 않는 것만 있다.
# Nuri의 부품에 없는 선택이 켜져 있으면 조용히 기본값을 쓰지 않고 오류로 알린다.

const LOCK_STATES = Dict{Any, Any}(0 => "unlocked", 1 => "locked")
const TURN_DIRECTIONS = Dict{Any, Any}(1 => "same", -1 => "opposite")
const SWITCH_VALUES = Dict{Any, Any}(0 => false, 1 => true, "off" => false, "on" => true)

# 여러 블록에 있는 선택값의 뜻. Simscape는 옛 블록에서 이름 대신 번호를 준다.
const DRIVELINE_CHOICES = Dict{String, Dict{Any, Any}}("rotation_direction" => TURN_DIRECTIONS,
    "initial_state_locked" => LOCK_STATES, "assembly_orientation" => Dict{Any, Any}(1 => "left", 2 => "right"),
    "transmission_direction" => Dict{Any, Any}(1 => "positive", 2 => "negative"),
    (key => SWITCH_VALUES for key in ("model_hardstop", "model_inertia", "model_pitch", "model_compliance",
        "model_resistance", "model_time_constant", "ShowGOut", "pulley_moveable", "idle_speed", "redline", "back_stop"))...)

# 한 블록에서만 뜻이 다른 선택값.
const DRIVELINE_BLOCK_CHOICES = Dict(
    "disc_friction_clutch" => Dict("unidirectional" => Dict{Any, Any}(0 => "bidirectional", 1 => "unidirectional")),
    "fundamental_friction_clutch" => Dict("unidirectional" => Dict{Any, Any}(0 => false, 1 => true,
        "bidirectional" => false, "unidirectional" => true),
        "thermal_port" => Dict{Any, Any}(0 => "omit", 1 => "model")),
    "double_sided_synchronizer" => Dict("model" => Dict{Any, Any}(1 => "clutch", 2 => "backlash", 3 => "dynamicmodal"),
        "initial_state_locked" => Dict{Any, Any}(1 => "lockedA", 2 => "coneLockedA", 3 => "unlocked", 4 => "coneLockedB",
            5 => "lockedB")),
    "synchronizer" => Dict("model" => Dict{Any, Any}(1 => "clutch", 2 => "backlash", 3 => "dynamicmodal"),
        "initial_state_locked" => Dict{Any, Any}(1 => "unlocked", 2 => "coneLocked", 3 => "locked")),
    "dog_clutch" => Dict("initial_state_engaged" => Dict{Any, Any}(0 => false, 1 => true, "unlocked" => false, "locked" => true)),
    "generic_engine" => Dict(
        "engine_type" => Dict{Any, Any}(1 => "spark_ignition", 2 => "diesel", "SI" => "spark_ignition"),
        "fc_model" => Dict{Any, Any}(0 => "off", "FuelOff" => "off", 1 => "per_revolution", 2 => "speed_torque",
            3 => "specific_torque", 4 => "specific_pressure")),
    "tire_magic_formula" => Dict("rolling_radius_model" => Dict{Any, Any}("Constant" => "constant",
            "MagicFormula" => "magic"), "resistance_model" => Dict{Any, Any}(1 => "constant"), "parameterization" =>
        Dict{Any, Any}(1 => "peak", 2 => "constant", 3 => "load", 4 => "signal", "PS" => "signal")),
)

DRIVELINE_BLOCK_CHOICES["longitudinal_vehicle"] = Dict(
    "vehParamType" => Dict{Any, Any}("Regular" => "coefficients", "Large" => "measured"),
    "SlopeInputType" => Dict{Any, Any}("Grade" => "grade", "GradePercent" => "grade_percent", "Angle" => "angle"))
const PROPELLER_CHOICES = Dict("direction" => Dict{Any, Any}("Positive" => "positive", "Negative" => "negative"),
    "parameterization" => Dict{Any, Any}("Constant" => "constant", "PolynomialFit" => "polynomial",
        "TabulatedJ" => "table", "TabulatedBeta" => "advance_angle"))
foreach(type -> DRIVELINE_BLOCK_CHOICES[type] = PROPELLER_CHOICES, ("marine_propeller", "aerodynamic_propeller"))
const TABLE_NAMES = Dict("parameterization" => Dict{Any, Any}("tlu" => "table", "TLU" => "table"))
foreach(type -> DRIVELINE_BLOCK_CHOICES[type] = TABLE_NAMES,
    ("nonlinear_translational_spring", "nonlinear_translational_damper", "nonlinear_rotational_damper"))

# 정수만 받는 값. 넷리스트의 값은 모두 실수다.
const DRIVELINE_INTEGERS = ("n_w", "piston_num", "numCyls", "numPorts")

# Nuri의 부품이 아직 받지 않는 선택 => 받는 값 (번호 또는 이름).
const FIXED_FRICTION = Dict("friction_model" => (1, "fixed"))
const DRIVELINE_REQUIRED = Dict(
    "disc_friction_clutch" => FIXED_FRICTION, "cone_clutch" => FIXED_FRICTION,
    "loaded_contact_rotational_friction" => FIXED_FRICTION, "loaded_contact_translational_friction" => FIXED_FRICTION,
    "double_sided_synchronizer" => FIXED_FRICTION,
    "rotational_power_sensor" => Dict("measurement_type" => (1, "instantaneous")),
    "translational_power_sensor" => Dict("measurement_type" => (1, "instantaneous")),
    "vehicle_body" => Dict("mass_var" => (0,), "Cd_var" => (0,), "model_hardstop" => (0,)),
    "generic_engine" => Dict("input_type" => ("NormalizedThrottle",), "model_parameterization" => (1, "polynomial"),
        "fc_interp_method" => (1, "linear")),
    "tire_magic_formula" => Dict("resistance_model" => (1, "constant", "magic"),
        (key => (1,) for key in ("lfzO", "lcx", "lmux", "lex", "lkx", "lhx", "lvx", "lmy"))...),
    "variable_ratio_transmission" => Dict("rotation_direction" => (1,), "losses_model" => (-1,), "initial_torque" => (0,)),
    "cable" => Dict("model_variable_rest_length" => (0,), "stretch_parameterization" => ("Constant",),
        "model_slack" => (0,), "model_mass" => (0,)),
    "torque_converter" => Dict("model_lag" => (0, "LagOff"), "cf_vector_parameterization" => (1, "SpeedToSqrtTorque"),
        "cf_vector_reference_speed" => (1, "ImpellerSpeedAlways")),
    "battery_system_level" => Dict("prm_R2" => ("Disabled",), "thermal_port" => ("omit", "model")),
    "marine_propeller" => Dict("rotational_ports" => ("Conserving",), "translational_ports" => ("Conserving",),
        "model_inertia" => (0,), "pitch_type" => (1, "constant")),
    "aerodynamic_propeller" => Dict("model_inertia" => (0,), "enable_collective_pitch_control" => (0,), "rotational_ports" => ("Conserving",), "translational_ports" => ("Conserving",)),
    "nonlinear_translational_spring" => Dict("symmetry" => (1, "symmetric"), "interp_method" => (1, "linear")),
    "nonlinear_translational_damper" => Dict("symmetry" => (1, "symmetric")),
    "nonlinear_rotational_damper" => Dict("symmetry" => (1, "symmetric")),
    "longitudinal_vehicle" => Dict("ShowBrakeIn" => (1, "on"), "ShowSlopeIn" => (1, "on"), "ShowWindIn" => (1, "on")),
    "piston_engine" => Dict("parameterization" => (1,), "shaft_dynamics" => (0,)),
    "air_spring" => Dict("parameterization" => ("Load",), "top_hard_stop" => (0,), "bottom_hard_stop" => (0,)),
)

# 끈 선택의 매개변수. 옮기지 않아야 부품이 쓰지 않는 값 때문에 거절하지 않는다.
const DRIVELINE_SWITCHED = Dict("model_hardstop" => ("upper_bound", "lower_bound", "hardstop_model", "k_endstop", "D_endstop",
    "transition", "coeff_rest", "w_tol_hardstop", "v_tol_hardstop", "trq_tol", "f_tol"))

"""
    adapt_driveline!(params, netlist, block, type)

Simscape Driveline 블록의 선택값을 Nuri의 이름으로 바꾸고, Nuri에 없는 선택이 켜져 있으면 `UnsupportedBlock`을 던진다.
"""
function adapt_driveline!(params, netlist, block, type)
    value(key) = physical_value(netlist, block, block.parameters[key]).value
    for (key, allowed) in get(DRIVELINE_REQUIRED, type, Dict())
        if haskey(block.parameters, key) && value(key) ∉ allowed
            throw(UnsupportedBlock(block.path, "$key = $(value(key)) 선택은 아직 옮기지 못함"))
        end
    end
    own_choices = get(DRIVELINE_BLOCK_CHOICES, type, Dict{String, Dict{Any, Any}}())
    for key in collect(keys(params))
        choices = get(own_choices, key, get(DRIVELINE_CHOICES, key, nothing))
        if choices !== nothing
            params[key] = get(choices, params[key], params[key])
        end
    end
    for key in DRIVELINE_INTEGERS
        if get(params, key, nothing) isa Real
            params[key] = Int(params[key])
        end
    end
    for (switch, keys) in DRIVELINE_SWITCHED
        if get(params, switch, true) in (false,)
            foreach(key -> delete!(params, key), keys)
        end
    end
    if endswith(type, "_propeller")
        params["reference_port"] = true
        # Nuri는 고른 방식이 쓰는 계수만 확인한다. 선택의 이름을 모르면 부품이 오류를 낸다.
    elseif type == "piston_engine"
        # 앞의 마찰 계수는 기준에 고정한 B의 베어링 것이라 토크를 내지 않는다.
        params["mu_visc"] = vec(params["mu_visc"])[end]
    elseif type == "motor_drive"
        params["eff"] = params["eff"] / 100
    end
    if type == "wind_turbine" && value("parameterization") in ("PowerThrust", 1)
        # 날개 각의 표까지 받는 것은 Wind Turbine (Mechanical)이다. 식은 같다.
        empty!(params)
        params["type"] = "wind_turbine_mechanical"
        for (name, key) in ("radius_m" => "R_rotor", "tip_speed_ratios" => "lambda_TLU",
                "power_coefficients" => "Cp_TLU", "wind_speed_threshold_m_s" => "v_thr", "speed_threshold_rad_s" => "w_thr",
                "air_density_kg_m3" => "rho_air", "inertia_kg_m2" => "rotor_inertia", "initial_speed_rad_s" => "init_rot_vel")
            params[name] = case_value(value(key), Symbol(name))
        end
        # 옮긴 신호의 각도는 늘 rad이므로 표의 점도 같은 단위의 수로 준다.
        params["pitch_angles_deg"] = vec(value("pitch_TLU")) .- value("root_pitch")
        params["include_inertia"] = value("model_inertia") in ("on", 1)
    elseif type == "wind_turbine"
        throw(UnsupportedBlock(block.path, "날개 단면으로 계산하는 풍력 터빈"))
    end
    if type == "belt_pulley"
        adapt_belt_pulley!(params, value)
    elseif type == "air_spring"
        adapt_air_spring!(params, netlist, block)
    elseif type in ("nonlinear_rotational_spring", "nonlinear_translational_spring", "nonlinear_rotational_damper",
            "nonlinear_translational_damper")
        adapt_nonlinear_coefficients!(params, block, value)
    elseif type == "vehicle_body" && get(params, "model_pitch", false) && value("suspension_model") in ("TLU", 2)
        adapt_suspension_tables!(params, block, value)
    end
    return params
end

# 표로 준 현가장치. 원점을 지나는 직선인 표는 강성과 감쇠 계수 하나와 같다.
function adapt_suspension_tables!(params, block, value)
    for (key, variable) in ("k_f" => "x_f", "b_f" => "v_f", "k_r" => "x_r", "b_r" => "v_r")
        forces, points = vec(value("$(key)_TLU")), vec(value("$(variable)_TLU"))
        slope = (forces[end] - forces[1]) / (points[end] - points[1])
        if !isapprox(forces, slope .* points; rtol=1e-9) || value("extrap_method") ∉ ("linear", 1)
            throw(UnsupportedBlock(block.path, "직선이 아닌 현가장치 표"))
        end
        params[key] = slope
    end
    return params
end

# 대칭이면 계수는 한 벌이고, 비대칭이면 양쪽의 계수가 따로 있다.
function adapt_nonlinear_coefficients!(params, block, value)
    symmetric = value("symmetry") in (1, "symmetric")
    for key in ("compression_coefficient_vector", "contraction_coefficient_vector", "negative_coefficient_vector")
        if symmetric
            delete!(params, key)
        end
    end
    if !symmetric
        positive = filter(key -> haskey(block.parameters, key),
            ["tension_coefficient_vector", "extension_coefficient_vector", "positive_coefficient_vector"])
        params["coefficient_vector"] = vec(value(only(positive)))
    end
    return params
end

# 이상 벨트는 마찰 모델이 없다. V 벨트는 홈의 반각 θ/2에서 마찰 계수가 μ / sin(θ/2)인 평벨트와 같다.
function adapt_belt_pulley!(params, value)
    belt = value("belt_type")
    if value("model_f_c") in ("off", 0)
        delete!(params, "linear_density")
    end
    if belt == "ideal"
        params["friction_model"] = "ideal"
    elseif belt == "v_belt"
        for key in ("mu", "mu_static", "mu_kinetic")
            params[key] = params[key] / sin(value("sheave_ang") / 2)
        end
    end
    return params
end

# 켜진 힘 목표는 시작 높이를 정한다: 멈춘 스프링의 하중 곡선에서 그 힘이 되는 높이다. 포트가 받는 힘은 −하중이다.
function adapt_air_spring!(params, netlist, block)
    force = physical_value(netlist, block, block.parameters["f"])
    height = physical_value(netlist, block, block.parameters["height"])
    if force.target == :on && (force.priority == "High" || !haskey(params, "height")) &&
            (height.target != :on || height.priority != "High")
        heights = vec(params["height_vector"])
        curve = NuriNetwork.SmoothCurve(heights, vec(params["load_vector"]))
        low, high = extrema(heights)
        for _ in 1:80
            middle = (low + high) / 2
            low, high = NuriNetwork.curve_value(curve, middle) > -force.value ? (middle, high) : (low, middle)
        end
        params["height"] = (low + high) / 2
    end
    return params
end

# Simscape 포트 (L1, …, R1, …) 차례의 Nuri 포트. 기호는 PORT_LAYOUTS와 같고, `>2`는 2번 출력, `<2:5`는 원소 네 개의
# 벡터 신호, `<1+2`는 두 입력에 함께 주는 신호, `_`는 기준점에만 이을 수 있는 포트다. 여기 없는 블록은 입력, 첫 포트, 출력, 둘째 포트의 차례다.
const DRIVELINE_LAYOUTS = Dict(
    "rotational_power_sensor" => "B F _ >", "translational_power_sensor" => "R S _ >", "generic_engine" => "< B >2 >1 F",
    "tire_magic_formula" => "< A > H", "vehicle_body" => "H > < > > <", "motor_drive" => "+ < R − > C",
    "longitudinal_vehicle" => "Axle < < < >*", "piston_engine" => "< B F", "marine_propeller" => "R A C", "aerodynamic_propeller" => "R A C", "belt_pulley" => "S C A B",
    "dog_clutch" => "S R > H", "double_sided_synchronizer" => "S R HA > > HB",
)

function driveline_layout(type, shape, count, params)
    names = [port.name for port in shape.ports]
    if type == "tire_magic_formula" && get(params, "parameterization", "") == "signal"
        return split("< <2:5 A > H")
    elseif type == "tire_magic_formula" && get(params, "rolling_radius_model", "") == "magic"
        return split("<1+2 A > H")
    elseif type == "belt_pulley" && count == 3
        return split("S A B")
    elseif type == "simple_gear" && length(names) == 3
        # 열 포트는 기준축 다음이다.
        return names[[1, 3, 2]]
    elseif type == "fundamental_friction_clutch" && length(names) == 3
        return ["<*"; names[[1, 3]]; ">*"; names[2:2]]
    elseif haskey(DRIVELINE_LAYOUTS, type)
        return split(DRIVELINE_LAYOUTS[type])
    end
    return length(names) <= 2 ? ["<*"; names[1:1]; ">*"; names[2:end]] : ["<*"; names; ">*"]
end

# 비틀림과 휨을 끈 축은 양 끝이 함께 도는 관성 하나다. 관성은 마디마다의 지름, 길이와 밀도에서 나온다.
is_rigid_shaft(block) = title(block) == "Flexible Shaft" && startswith(get(block.parameters, "modelTorsion", ""), "false")

function rigid_shaft_parameters(netlist, block)
    require_choices(netlist, block, ["modelTransverse" => false, "parameterization" => "MaterialPropertiesVaried"])
    value(key) = vec(collect(physical_value(netlist, block, block.parameters[key]).value))
    if any(!iszero, value("mu_visc")) || any(!iszero, value("mu_visc_BF"))
        throw(UnsupportedBlock(block.path, "베어링 마찰이 있는 강체 축"))
    end
    polar_moments = pi / 32 .* (value("diameter_outers") .^ 4 .- value("diameter_inners") .^ 4)
    return Dict{String, Any}("type" => "inertia", "inertia" => sum(only(value("density")) .* polar_moments .* value("lengths")),
        "w" => only(value("initial_velocity")))
end
