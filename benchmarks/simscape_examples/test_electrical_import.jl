# 실제 부품 자료를 읽지 않고 전기 회로 변환을 확인한다.
module ElectricalImportTests

using Test
using TOML
using NuriCore
include("SimscapeExamples.jl")
const Examples = SimscapeExamples

function example(folder)
    open(joinpath(folder, "Synthetic.netlist.txt"), "w") do io
        println(io, "StartTime: 0")
        println(io, "StopTime: 1")
        println(io, "## 블록")
        println(io, "### Synthetic/gauge")
        println(io, "  K: 2.25 [1]")
        println(io, "  R: 0.12 [kOhm]")
        println(io, "### Synthetic/source")
        println(io, "  v0: 10000 [mV]")
        println(io, "### Synthetic/motor")
        println(io, "  Ra: 2.1 [Ohm]")
        println(io, "  La: 4 [mH]")
        println(io, "  Step: 0.9 [deg]")
        println(io, "  speed0: 30 [rpm]")
        println(io, "### Synthetic/pressure")
        println(io, "type: UniformRandomNumber")
        println(io, "  Minimum: 0")
        println(io, "  Maximum: 1")
        println(io, "  Seed: 0")
        println(io, "  SampleTime: 0.5")
        println(io, "### Synthetic/wave")
        println(io, "type: Sin")
        println(io, "  SineType: Time based")
        println(io, "  TimeSource: Use simulation time")
        println(io, "  Amplitude: 2")
        println(io, "  Bias: 1")
        println(io, "  Frequency: pi")
        println(io, "  Phase: 0")
        println(io, "  SampleTime: 0.5")
    end
    return Examples.read_netlist(folder)
end

function component(model, label, kind)
    block = model.blocks["Synthetic/" * label]
    warnings = String[]
    params = Examples.component_parameters(model, block, kind, warnings)
    @test isempty(warnings)
    fitted, shape = Examples.fit_component(params)
    roles = Examples.port_roles(kind, shape, length(shape.ports) + length(shape.inputs), block, fitted)
    return params, roles
end

function solve(model, label)
    builder = Examples.CaseBuilder(model)
    output = only(Examples.simulink_signal(builder, "Synthetic/" * label, 1))
    data = Examples.case_dictionary(builder; t_end=1.0, n_steps=8, relative_tolerance=1e-8,
        absolute_tolerance=1e-8, maximum_step=Inf)
    path = joinpath(model.folder, "signal.toml")
    open(io -> TOML.print(io, data), path, "w")
    result = NuriCore.run_case(NuriCore.load_case(path))
    name = first(rsplit(output, ':'; limit=2))
    return vec(result.outputs[name])
end

@testset "게이지와 전원, 스텝 모터의 단위와 연결" begin
    mktempdir() do root
        model = example(mkdir(joinpath(root, "Synthetic")))
        gauge, roles = component(model, "gauge", "strain_gauge")
        @test gauge["gauge_factor"] == 2.25
        @test gauge["R"] ≈ 120
        @test roles == [(:input, 1), (:node, 1), (:node, 2)]
        rail, roles = component(model, "source", "positive_supply_rail")
        @test rail["V"] ≈ 10
        model.blocks["Synthetic/source"].parameters["V"] = "5 [V]"
        direct, roles = component(model, "source", "positive_supply_rail")
        @test direct["V"] == 5
        motor, roles = component(model, "motor", "stepper_motor")
        @test motor["R"] ≈ 2.1
        @test motor["L"] ≈ 0.004
        @test motor["step_angle"] ≈ 0.9
        @test motor["w0"] ≈ pi
        @test roles == [(:node, i) for i in (1, 2, 3, 4, 6, 5)]
    end
end

@testset "균등분포의 시드와 표본 사이 출력" begin
    # PC의 Simulink에서 별도로 만든 단일 신호의 첫째와 21번째 표본이다.
    for (seed, first_value, last_value) in (
        (0, 0.2189591863280904, 0.5269287775861698),
        (1, 0.5129089357857168, 0.3608220668327166),
        (32768, 0.2564544678928584, 0.1804110334163583),
        (65536, 7.826369259425611e-6, 0.4174859744578069),
        (2147483647, 0.9999921736307406, 0.5825140255421931))
        values = Examples.uniform_samples(seed, 0, 1, 21)
        @test first(values) ≈ first_value
        @test last(values) ≈ last_value
        @test Examples.uniform_samples(seed, -2, 3, 21) ≈ -2 .+ 5 .* values
    end
    mktempdir() do root
        model = example(mkdir(joinpath(root, "Synthetic")))
        held = solve(model, "pressure")
        @test held[1:4] ≈ fill(0.2189591863280904, 4)
        @test held[6:8] ≈ fill(0.04704461621448613, 3)
        @test held == solve(model, "pressure")
        for (key, text) in (("Seed", "-1"), ("Seed", "1.5"), ("Seed", "2147483648"),
                ("Maximum", "0"), ("SampleTime", "-1"), ("SampleTime", "0.001"))
            trial = deepcopy(model)
            trial.blocks["Synthetic/pressure"].parameters[key] = text
            @test_throws Examples.UnsupportedBlock solve(trial, "pressure")
        end
        model.settings["StartTime"] = "0.01"
        @test_throws Examples.UnsupportedBlock solve(model, "pressure")
    end
end

@testset "사인파의 연속 출력과 이산 출력" begin
    mktempdir() do root
        model = example(mkdir(joinpath(root, "Synthetic")))
        @test solve(model, "wave") ≈ [1, 1, 1, 1, 3, 3, 3, 3, 1]
        wave = model.blocks["Synthetic/wave"]
        for period in ("0", "-1")
            wave.parameters["SampleTime"] = period
            @test solve(model, "wave") ≈ 1 .+ 2 .* sinpi.(0:0.125:1)
        end
        wave.parameters["SampleTime"] = "-0.5"
        @test_throws Examples.UnsupportedBlock solve(model, "wave")
    end
end

# 실제 예제와 독립된 작은 수치로 축 순서와 단위, 선택 분기를 확인한다.
function synthetic_device(parameters)
    return Examples.NetlistBlock("Synthetic/device", "", "", parameters,
        Pair{String, String}[], Pair{String, String}[])
end

@testset "전동기 정격점과 토크 한계" begin
    mktempdir() do root
        model = example(mkdir(joinpath(root, "Synthetic")))
        params = Dict("J" => "0 [kg*m^2]", "lam" => "0 [N*m/(rad/s)]", "speed0" => "0 [rpm]",
            "Tc" => "0.1 [s]", "Res" => "0 [Ohm]", "EnableSwitch" => "0 [1]",
            "overtorque_param" => "option = no (enum.name) [1]", "TabulateLossesForMultipleTemperatures" => "0 [1]",
            "torque_speed_param" => "1 [1]", "w_t" => "[0 30 60 90] [rpm]", "T_t" => "[3 2 1 0] [N*m]",
            "losses_param" => "1 [1]", "eff" => "80 [1]", "w_eff" => "60 [rpm]", "T_eff" => "1 [N*m]",
            "Pbase" => "0.5 [W]", "Piron" => "0.25 [W]")
        block = synthetic_device(params)
        mapped = Examples.motor_drive_parameters(model, block)
        @test mapped["limit_model"] == "table"
        @test mapped["limit_speeds_rad_s"] ≈ [0, π, 2π, 3π]
        @test mapped["limit_torques_N_m"] == [3, 2, 1, 0]
        @test mapped["efficiency_speed_rad_s"] ≈ 2π
        @test mapped["efficiency_percent"] == 80
        @test mapped["base_loss_W"] == 0.5
        @test mapped["iron_loss_W"] == 0.25
        @test first(Examples.fit_component(mapped))["inertia_kg_m2"] == 0
        # 저장된 토크 표가 4점이 아니어도 비활성 표가 변환을 막지 않는다.
        for count in (3, 5)
            trial = copy(params)
            trial["w_t"] = "[" * join(0:count-1, " ") * "] [rad/s]"
            trial["T_t"] = "[" * join(count-1:-1:0, " ") * "] [N*m]"
            converted = Examples.motor_drive_parameters(model, synthetic_device(trial))
            fitted = first(Examples.fit_component(converted))
            @test fitted["limit_torques_N_m"] == collect(count-1:-1:0)
            @test fitted["limit_speeds_rad_s"] == collect(0:count-1)
        end
        params["torque_speed_param"] = "choice = torque_power (enum.name) [1]"
        params["torque_max"] = "2 [N*m]"
        params["power_max"] = "20 [W]"
        mapped = Examples.motor_drive_parameters(model, block)
        @test mapped["max_torque_N_m"] == 2
        @test mapped["max_power_W"] == 20
        @test !haskey(mapped, "limit_speeds_rad_s")
        params["losses_param"] = "99 [1]"
        @test_throws Examples.UnsupportedBlock Examples.motor_drive_parameters(model, block)
        params["losses_param"] = "1 [1]"
        params["torque_speed_param"] = "99 [1]"
        @test_throws Examples.UnsupportedBlock Examples.motor_drive_parameters(model, block)
    end
end

@testset "효율표의 전동·회생과 정지점" begin
    speeds, torques, losses = Examples.motor_loss_grid("motor", [0.0, 10.0], [-2.0, 0.0, 2.0],
        [80.0 80.0 80.0; 75.0 80.0 80.0])
    @test speeds == [-10, 0, 10]
    @test torques == [0, 2]
    @test losses[1] ≈ [0, 20 * (1 - 0.75)]
    @test losses[2] == [0, 0]
    @test losses[3] ≈ [0, 20 * (1 / 0.8 - 1)]
    @test_throws Examples.UnsupportedBlock Examples.motor_loss_grid("motor", [0, 1], [-1, 1], [80 80; 80 0])
    @test_throws Examples.UnsupportedBlock Examples.motor_loss_grid("motor", [0, 0], [-1, 1], fill(80, 2, 2))
end

@testset "역회복 다이오드의 활성 설정과 단위" begin
    mktempdir() do root
        model = example(mkdir(joinpath(root, "Synthetic")))
        params = Dict("#ssc" => "ee.semiconductors.diode",
            "ModelType" => "enum = exponential (example.Model) [1]",
            "fidelity_level" => "enum = includeChargeDyn (example.Fidelity) [1]",
            "Q_param" => "enum = peaktime (example.Recovery) [1]",
            "C_param" => "1 [1]", "prmExp" => "1 [1]", "T_param" => "1 [1]",
            "N_series" => "1 [1]", "N_parallel" => "1 [1]", "ZenerEnable" => "false = 0 [1]",
            "Tmeas" => "25 [degC]", "Tdevice" => "298.15 [K]",
            "I12" => "[1 10] [A]", "V12" => "[0.64 0.94] [V]", "RS" => "20 [mOhm]",
            "CJ" => "0.8 [nF]", "iF" => "5 [A]", "iRM" => "-3 [A]",
            "didt" => "-60 [A/us]", "trr" => "115 [ns]")
        device = synthetic_device(params)
        warnings = String[]
        mapped = Examples.component_parameters(model, device, "diode", warnings)
        @test isempty(warnings)
        @test mapped["type"] == "recovery_diode"
        @test mapped["currents_A"] == [1, 10]
        @test mapped["voltages_V"] == [0.64, 0.94]
        @test mapped["slope_A_s"] ≈ -6.0e7
        @test mapped["junction_capacitance_F"] ≈ 8e-10
        @test mapped["recovery_s"] ≈ 115e-9
        @test mapped["series_resistance_Ohm"] ≈ 0.02
        _, shape = Examples.fit_component(TOML.parse(sprint(TOML.print, mapped)))
        @test [port.name for port in shape.ports] == ["+", "−"]
        params["Q_param"] = "enum = peakcharge (example.Recovery) [1]"
        @test isnothing(Examples.recovery_diode_parameters(model, device, warnings))
        @test length(warnings) == 1
        params["#ssc"] = "foundation.electrical.elements.diode"
        @test isnothing(Examples.recovery_diode_parameters(model, device, warnings))
        @test length(warnings) == 1
    end
end

@testset "IGBT 사건형은 상세형의 비활성 설정을 읽지 않는다" begin
    mktempdir() do root
        model = example(mkdir(joinpath(root, "Synthetic")))
        params = Dict("#ssc" => "ee.semiconductors.igbt_event_based", "model_type" => "99 [1]",
            "C_param" => "99 [1]", "Ic_vec1" => "[0 10 50] [A]", "Vce_vec1" => "[0 1 1.4] [V]",
            "Goff" => "1e-5 [1/Ohm]", "Vth" => "6 [V]", "Rmiller" => "100 [mOhm]",
            "t_on" => "100 [ns]", "t_rise" => "0.4 [us]", "t_off" => "200 [ns]",
            "t_fall" => "600 [ns]", "v_meas" => "120 [V]")
        block = synthetic_device(params)
        mapped = Examples.igbt_parameters(model, block)
        @test mapped["type"] == "event_igbt"
        @test mapped["current_A"] == [0, 10, 50]
        @test mapped["voltage_V"] == [0, 1, 1.4]
        @test mapped["miller_resistance_Ohm"] ≈ 0.1
        @test mapped["turn_on_delay_s"] ≈ 1e-7
        @test mapped["rise_time_s"] ≈ 4e-7
        @test mapped["fall_time_s"] ≈ 6e-7
        @test !haskey(mapped, "Cies_F")
        saved = sprint(TOML.print, mapped)
        _, shape = Examples.fit_component(TOML.parse(saved))
        @test [port.name for port in shape.ports] == ["G", "C", "E"]
        params["#ssc"] = "ee.semiconductors.igbt_event_based_thermal"
        @test_throws Examples.UnsupportedBlock Examples.igbt_parameters(model, block)
        params["#ssc"] = "ee.semiconductors.igbt_event_based"
        delete!(params, "t_fall")
        @test_throws Examples.UnsupportedBlock Examples.igbt_parameters(model, block)
    end
end

@testset "정격점 이득의 적용 범위" begin
    mktempdir() do root
        model = example(mkdir(joinpath(root, "Synthetic")))
        params = Dict("model_type" => "1 [1]", "C_param" => "1 [1]", "Ices" => "2 [mA]",
            "Vces" => "600 [V]", "Vth" => "6 [V]", "Vce_sat" => "2.6 [V]", "Ice_sat" => "300 [A]",
            "Vge_sat" => "15 [V]", "ec" => "3 [1]", "VAF" => "200 [V]", "BF" => "1 [1]",
            "RC" => "0.001 [Ohm]", "RE" => "0.001 [Ohm]", "RG" => "0.001 [Ohm]",
            "Tmeas" => "25 [degC]", "Tdevice" => "25 [degC]", "TF" => "150 [ns]",
            "C_ies" => "26.4 [nF]", "C_res" => "2.7 [nF]", "C_oes" => "0 [nF]",
            "charge_linearity_param" => "1 [1]", "T_param" => "1 [1]")
        block = synthetic_device(params)
        mapped = Examples.igbt_parameters(model, block)
        @test mapped["rating_fit"] == "simscape"
        restored = TOML.parse(sprint(TOML.print, mapped))
        @test first(Examples.fit_component(restored))["rating_fit"] == "simscape"
        params["T_param"] = "2 [1]"
        params["Tmeas2"] = "125 [degC]"
        params["Ices_T2"] = "100 [mA]"
        params["Vce_sat_T2"] = "3 [V]"
        @test !haskey(Examples.igbt_parameters(model, block), "rating_fit")
    end
end

@testset "IGBT 온도별 전류표의 축과 케이스 왕복" begin
    mktempdir() do root
        model = example(mkdir(joinpath(root, "Synthetic")))
        folder = mkdir(joinpath(model.folder, "data"))
        file = joinpath(folder, "current.csv")
        header = "# 크기 [2 3 2], 아래는 (첫 차원) x (나머지)\n"
        write(file, header, "0,1,2,0,5,6\n0,3,4,0,7,8\n")
        params = Dict("model_type" => "3 [1]", "C_param" => "3 [1]", "Vge_vec" => "[0 8] [V]",
            "Vce_vec" => "[0 5 10] [V]", "T_vec" => "[25 125] [degC]", "Tdevice_3D" => "75 [degC]",
            "Ic_mat_3D" => "크기 [2 3 2], 값은 data/current.csv [A]", "TT" => "2 [us]", "TF" => "0.5 [us]", "RG" => "1 [Ohm]",
            "C_Vce_vec" => "[0 10] [V]", "C_ies_vec" => "[5 4] [nF]", "C_res_vec" => "[1 1] [nF]",
            "C_oes_vec" => "[2 2] [nF]")
        block = synthetic_device(params)
        mapped = Examples.igbt_parameters(model, block)
        @test mapped["temperature_K"] ≈ 348.15
        @test mapped["table_temperatures_K"] ≈ [298.15, 398.15]
        @test mapped["table_transit_time_s"] ≈ 2e-6
        @test mapped["Cies_table_F"] ≈ [5e-9, 4e-9]
        @test mapped["capacitance_series_Ohm"] == 1e-6
        trial = Examples.CaseBuilder(model)
        @test Examples.example_absolute_tolerance(trial, nothing) == 1e-8
        trial.components["devices"] = [copy(mapped)]
        @test Examples.example_absolute_tolerance(trial, nothing) == 1e-11
        @test Examples.example_absolute_tolerance(trial, 1e-13) == 1e-13
        @test Examples.example_absolute_tolerance(trial, 1e-7) == 1e-7
        trial.components["devices"][1]["capacitance_series_Ohm"] = 0.0
        @test Examples.example_absolute_tolerance(trial, nothing) == 1e-8
        trial.components["devices"][1]["capacitance_series_Ohm"] = 1e-6
        trial.components["devices"][1]["type"] = "diode"
        @test Examples.example_absolute_tolerance(trial, nothing) == 1e-8
        @test mapped["table_current_A"][2][3] == [4, 8]
        @test mapped["table_current_A"][1][2] == [1, 5]
        restored = TOML.parse(sprint(TOML.print, mapped))
        @test first(Examples.fit_component(restored))["table_current_A"] == mapped["table_current_A"]
        @test first(Examples.fit_component(restored))["capacitance_series_Ohm"] == 1e-6
        params["Ic_mat_3D"] = "크기 [2 2 3], 값은 data/current.csv [A]"
        @test_throws Examples.UnsupportedBlock Examples.igbt_parameters(model, block)
        params["Ic_mat_3D"] = "크기 [2 3 2], 값은 data/current.csv [A]"
        write(file, header, "0,1,2\n0,3,4\n")
        @test_throws Examples.UnsupportedBlock Examples.igbt_parameters(model, block)
        write(file, "# 크기 [2 2 3], 잘못된 머리글\n0,1,2,0,5,6\n0,3,4,0,7,8\n")
        @test_throws Examples.UnsupportedBlock Examples.igbt_parameters(model, block)
    end
end

function signal_device!(model, label, kind, params)
    path = "Synthetic/" * label
    block = Examples.NetlistBlock(path, "", kind, params, Pair{String, String}[], Pair{String, String}[])
    model.blocks[path] = block
    push!(model.order, path)
    return block
end

@testset "수동 스위치 위치와 같은 포트의 버스 요소" begin
    mktempdir() do root
        model = example(mkdir(joinpath(root, "Synthetic")))
        switch = signal_device!(model, "switch", "ManualSwitch", Dict("CurrentSetting" => "0"))
        selector = signal_device!(model, "read", "BusSelector", Dict("OutputSignals" => "second"))
        model.sources[(selector.path, 1)] = ("Synthetic/outputs", 1)
        for (index, label) in enumerate(("first", "second"))
            source = signal_device!(model, label, "Constant", Dict("Value" => string(index)))
            model.sources[(switch.path, index)] = (source.path, 1)
            output = signal_device!(model, "outputs/$label", "Outport",
                Dict("IsBusElementPort" => "on", "Port" => "1", "Element" => label))
            model.sources[(output.path, 1)] = (source.path, 1)
        end
        @test solve(model, "read") == fill(2.0, 9)
        selector.parameters["OutputSignals"] = "unknown"
        @test_throws Examples.UnsupportedBlock solve(model, "read")
        @test solve(model, "switch") == fill(2.0, 9)
        switch.parameters["CurrentSetting"] = "1"
        @test solve(model, "switch") == ones(9)
        switch.parameters["CurrentSetting"] = "2"
        @test_throws Examples.UnsupportedBlock solve(model, "switch")
    end
end

@testset "게이트 드라이버의 열거 번호와 이름" begin
    params = Dict("uHighValue" => "0.7", "uLowValue" => "0.3", "uHigh" => "2 [V]", "uLow" => "0.8 [V]",
        "vHigh" => "15 [V]", "vLow" => "0 [V]", "tHigh" => "0 [ns]", "tLow" => "0 [ns]",
        "rHigh" => "4.7 [Ohm]", "rLow" => "4.7 [Ohm]", "tRise" => "20 [ns]", "tFall" => "20 [ns]",
        "cLoad" => "10 [nF]", "port_option" => "0", "parameterization" => "1")
    mktempdir() do root
        model = example(mkdir(joinpath(root, "Synthetic")))
        block = synthetic_device(params)
        mapped = Examples.gate_driver_parameters(model, block)
        @test mapped["input"] == "ps"
        @test mapped["parameterization"] == "impedance"
        params["parameterization"] = "choice = outputImpedance (enum.name) [1]"
        @test Examples.gate_driver_parameters(model, block) == mapped
        params["port_option"] = "1"
        params["parameterization"] = "2"
        alternate = Examples.gate_driver_parameters(model, block)
        @test alternate["input"] == "electrical"
        @test alternate["parameterization"] == "rise_fall"
        params["parameterization"] = "3"
        @test_throws Examples.UnsupportedBlock Examples.gate_driver_parameters(model, block)
    end
end

@testset "과부하 표와 네 구간의 토크 경계" begin
    mktempdir() do root
        model = example(mkdir(joinpath(root, "Synthetic")))
        mask = signal_device!(model, "control", "SubSystem", Dict("MaxContinuousTorque" => "[20 10]",
            "RPM" => "[0 120]", "RecoveryTime" => "4", "FirstLimitDuration" => "1",
            "SecondLimitDuration" => "2", "ThirdLimitDuration" => "3", "FirstLimitPercentOvertorque" => "50",
            "SecondLimitPercentOvertorque" => "25", "ThirdLimitPercentOvertorque" => "10"))
        choose = signal_device!(model, "control/select", "SubSystem",
            Dict("#function" => "function y = chooser(a,b,c,d)"))
        for (index, value) in enumerate([19, 20, 22, 25])
            source = signal_device!(model, "control/source$index", "Constant", Dict("Value" => string(value)))
            model.sources[(choose.path, index)] = (source.path, 1)
        end
        builder = Examples.CaseBuilder(model)
        @test Examples.drive_limit_parameter(builder, choose, "baselineLimit(1,:).*envelopes(2,1)") == [30.0 15.0]
        @test Examples.drive_limit_parameter(builder, choose, "baselineLimit(1,:).*envelopes(2,4)") == [20.0 10.0]
        @test Examples.drive_limit_parameter(builder, choose, "baselineLimit(2,:)") == [0.0 120.0]
        # 마스크의 회복 시간은 4초다. 계시기는 1 + 2 + 3초의 과부하 구간을 포함한다.
        @test Examples.parameter(builder, mask, "RecoveryTime") == 4
        @test Examples.drive_duration_bounds(builder, mask) == [1, 3, 6]
        @test Examples.drive_limit_parameter(builder, choose, "resetTime") == 1 + 2 + 3 + 4
        mask.parameters["FirstLimitDuration"] = "0"
        @test_throws Examples.UnsupportedBlock Examples.drive_duration_bounds(builder, mask)
        mask.parameters["FirstLimitDuration"] = "1"
        for (demand, band) in ((19, 4), (20, 3), (22, 2), (25, 1))
            model.blocks["Synthetic/control/source1"].parameters["Value"] = string(demand)
            @test solve(model, "control/select") == fill(Float64(band), 9)
        end
    end
end

end
