# 한 사분면 초퍼의 전력 단자와 게이트를 분리하고 제어기의 상승 카운터를 만든다.
const ONE_CHOPPER_LIBRARY = "ee_lib/Semiconductors & Converters/Converters/One-Quadrant Chopper"
const PWM_LIBRARY = "eePwmGenerator/PWM Generator"

function one_chopper_parameters(netlist, block)
    if circuit_value(netlist, block, "port_option").value != "ps"
        throw(UnsupportedBlock(block.path, "한 사분면 초퍼는 물리 신호 게이트만 지원함"))
    end
    quadrant = circuit_number(netlist, block, "chopper_type")
    if quadrant != 1 && quadrant != 2
        throw(UnsupportedBlock(block.path, "한 사분면 초퍼의 방향이 정해지지 않음"))
    end
    device = circuit_number(netlist, block, "device_type")
    if device != 2 && device != 4
        throw(UnsupportedBlock(block.path, "한 사분면 초퍼는 이상 스위치와 MOSFET만 지원함"))
    end
    if circuit_number(netlist, block, "diode_param") != 2 || circuit_number(netlist, block, "snubber_type") != 0
        throw(UnsupportedBlock(block.path, "한 사분면 초퍼에는 정적 다이오드와 스너버 없음 설정이 필요함"))
    end
    resistance = device == 4 ? "Rds" : "Ron"
    return Dict{String, Any}("type" => "one_quadrant_chopper",
        "chopper_type" => (quadrant == 1 ? "class_a" : "class_b"),
        "switching_device" => (device == 4 ? "mosfet" : "ideal"),
        "on_resistance_Ohm" => circuit_number(netlist, block, resistance),
        "off_conductance_S" => circuit_number(netlist, block, "Goff"),
        "threshold_V" => circuit_number(netlist, block, "Vth"),
        "diode_forward_voltage_V" => circuit_number(netlist, block, "diode_Vf"),
        "diode_on_resistance_Ohm" => circuit_number(netlist, block, "diode_Ron"),
        "diode_off_conductance_S" => circuit_number(netlist, block, "diode_Goff"))
end

# 정수 카운터는 0부터 N - 1까지 센다. 여러 주기 후에도 시간의 누적 반올림이 없다.
function rising_carrier!(builder, name, count, step_s)
    zero_value = constant_signal!(builder, 0.0)
    one_value = constant_signal!(builder, 1.0)
    counter = signal_block!(builder, "$name counter", "discrete_state_space", ["$name next:1"];
        A=[[0.0]], B=[[1.0]], C=[[1.0]], D=[[0.0]], x0=[0.0], sample_time=step_s)
    advance = signal_block!(builder, "$name advance", "sum", [counter, one_value]; signs=[1, 1])
    signal_block!(builder, "$name next", "ps_switch", [zero_value, counter, advance];
        Threshold=Float64(count - 1), ZeroCross=false)
    # k/(N−1)와 k×(1/(N−1))은 동률에서 한 칸 다르게 반올림될 수 있다.
    maximum = constant_signal!(builder, Float64(count - 1))
    return signal_block!(builder, "$name ramp", "divide", [counter, maximum])
end

function pwm_input!(builder, block, name, step_s)
    input = get(builder.netlist.sources, (block.path, 1), nothing)
    if isnothing(input)
        throw(UnsupportedBlock(block.path, "PWM의 듀티비 입력이 없음"))
    end
    rate = get(builder.netlist.blocks, first(input), nothing)
    duty = only(source_signal(builder, block.path, 1))
    if !isnothing(rate) && rate.type == "RateTransition"
        if !is_on(rate, "Integrity") || !is_on(rate, "Deterministic") ||
                get(rate.parameters, "OutPortSampleTimeOpt", "") != "Specify" ||
                controller_scalar(builder, rate, "OutPortSampleTime") != step_s
            throw(UnsupportedBlock(rate.path, "PWM 표본 주기와 속도 전환이 일치하지 않음"))
        end
        incoming = scope_input_periods(builder, rate.path, 1)
        if length(incoming) != 1 || only(incoming) < step_s
            throw(UnsupportedBlock(rate.path, "PWM에 들어오는 듀티비의 갱신 주기를 모름"))
        end
        slow_s = only(incoming)
        if slow_s > step_s
            ticks = slow_s / step_s
            if !isfinite(ticks) || !isapprox(ticks, round(ticks); rtol=1e-12)
                throw(UnsupportedBlock(rate.path, "제어 주기가 PWM 표본 주기의 정수배가 아님"))
            end
            # 무결성과 결정성이 켜진 느린 신호에서 빠른 신호로 갈 때 한 제어 주기를 지연한다.
            initial = controller_scalar(builder, rate, "InitialCondition")
            return signal_block!(builder, "$name previous", "discrete_state_space", [duty];
                A=[[0.0]], B=[[1.0]], C=[[1.0]], D=[[0.0]], x0=[initial], sample_time=slow_s)
        end
    end
    return signal_block!(builder, "$name sampled", "discrete_state_space", [duty];
        D=[[1.0]], sample_time=step_s, record_current_sample=true)
end

function pwm_library!(builder, block, port)
    if block.library != PWM_LIBRARY || port != 1 || input_ports(builder, block.path) != [1]
        throw(UnsupportedBlock(block.path, "PWM의 단일 입력과 출력을 확인할 수 없음"))
    end
    if get(block.parameters, "CarrCount", "") != "Up" || controller_scalar(builder, block, "Tdelay") != 0
        throw(UnsupportedBlock(block.path, "PWM은 지연 없는 상승 카운터만 지원함"))
    end
    step_s = controller_scalar(builder, block, "Ts")
    period_s = controller_scalar(builder, block, "Tper")
    ratio = period_s / step_s
    if step_s <= 0 || period_s <= 0 || !isfinite(ratio) || !isapprox(ratio, round(ratio); rtol=1e-12) ||
            round(ratio) ∉ (10, 16, 20)
        throw(UnsupportedBlock(block.path, "PWM 한 주기의 표본 수가 확인한 범위 밖임"))
    end
    count = round(Int, ratio)
    name = single_output!(builder, block, port)
    duty = pwm_input!(builder, block, name, step_s)
    carrier = rising_carrier!(builder, name, count, step_s)
    difference = signal_block!(builder, "$name difference", "sum", [carrier, duty]; signs=[1, -1])
    zero_value = constant_signal!(builder, 0.0)
    one_value = constant_signal!(builder, 1.0)
    gate = signal_block!(builder, "$name compare", "ps_switch", [zero_value, difference, one_value];
        Threshold=0.0, ZeroCross=false)
    signal_block!(builder, name, "ps_switch", [one_value, duty, gate]; Threshold=1.0, ZeroCross=false)
    return nothing
end

# 인덕터 하나와 이상 전원만 있는 PWM 구동은 표본마다 스위치가 바뀐다.
# 다단법이 이력 재시작을 반복하면 듀티비의 양자화 경계에서 펄스 폭이 한 칸씩 바뀐다.
# 전하 동특성, 스너버나 다른 상태가 있는 회로에는 이 선택을 확대하지 않는다.
function drive_integration_method(builder, networks)
    if length(networks) != 1 || !any(block -> block.library == PWM_LIBRARY, values(builder.netlist.blocks))
        return "bdf"
    end
    parts = only(networks)["component"]
    coils = filter(part -> part["type"] == "inductor", parts)
    choppers = filter(part -> part["type"] == "one_quadrant_chopper", parts)
    if length(coils) != 1 || length(choppers) != 1
        return "bdf"
    end
    for part in parts
        if part["type"] ∉ ("inductor", "one_quadrant_chopper", "dc_voltage_source", "current_sensor", "voltage_sensor")
            return "bdf"
        end
    end
    chopper = only(choppers)
    if get(chopper, "snubber", "none") != "none" || get(chopper, "switching_device", "ideal") ∉ ("ideal", "mosfet")
        return "bdf"
    end
    return "dopri5"
end
