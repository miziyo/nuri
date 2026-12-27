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

end
