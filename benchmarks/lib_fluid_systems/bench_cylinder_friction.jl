# 단일 유체 실린더 마찰 3종의 힘을 Simscape 시계열과 대조한다.
module CylinderFrictionBenchmark

using Test
using NuriCore: load_case, run_case
using NuriNetwork
using NuriSystem

@testset "502b 실린더 마찰 (IL, IL-PB, TL)" begin
    for name in ("IL", "IL-PB", "TL"), low_pressure in (false, true)
        suffix = replace(lowercase(name), "-" => "_")
        file = "cylinder_friction_$suffix.toml"
        example = joinpath(@__DIR__, "..", "..", "examples", "lib_fluid_systems", file)
        case = load_case(example)
        label = name
        if low_pressure
            network = only(block for block in case.params["block"] if block["name"] == "net")
            parts = Dict(part["name"] => part for part in network["component"])
            parts["pressure_a"]["reservoir_pressure"] = 4e4
            parts["pressure_b"]["reservoir_pressure"] = 7e5
            friction = parts["friction"]
            friction["pressure_spec"] = "specified"
            friction["environment_pressure"] = 2e5
            friction["preload_force"] = 12.0
            friction["breakaway_Coulomb_ratio"] = 1.5
            friction["breakaway_velocity"] = 0.075
            friction["viscous_coeff"] = 50.0
            friction["Coulomb_coeff"] = 4e-6
            label = name * "_low"
        end
        result = run_case(case)
        path = joinpath(dirname(@__DIR__), "data", "simscape_lib_fluid_systems_cylinder_friction_$label.csv")
        rows = readlines(path)[2:end]
        @test length(rows) == 101
        @test size(result.outputs["net"]) == (1, length(rows))
        reference = zeros(length(rows))
        for (i, row) in enumerate(rows)
            t, force = parse.(Float64, split(row, ','))
            @test result.t[i] ≈ t
            reference[i] = force
        end
        @test minimum(reference) < 0 < maximum(reference)
        difference = result.outputs["net"][1, :] - reference
        error_ratio = maximum(abs, difference) / maximum(abs, reference)
        println("CYLINDER_FRICTION $label force_N simscape=$error_ratio")
        @test error_ratio <= 1e-8
    end
end

end
