# 505c 관의 점성 손실과 체적실 압력으로 밀도, 점도, 체적 탄성 계수를 함께 대조한다.
module HydraulicFluidHBenchmark

using Test
using NuriCore: load_case, run_case
using NuriNetwork
using NuriSystem

const FLUID_NAMES = ("skydrol_ld_4", "skydrol_500_4", "skydrol_5", "hy_jet", "f_83282", "f_5606",
    "f_87257", "oil_10w", "oil_30w", "oil_50w", "oil_sae_30", "oil_sae_50", "atf_dexron", "iso_vg_22",
    "iso_vg_32", "iso_vg_46", "brake_dot_3", "brake_dot_4", "brake_dot_5", "gasoline", "diesel_fuel",
    "jet_fuel", "water_glycol", "water")

function compare(k, solver)
    case = load_case(joinpath(@__DIR__, "..", "..", "examples", "lib_fluid_systems", "hydraulic_fluid_h.toml"))
    net = case.params["block"][2]
    net["linear_solver"] = solver
    prop = first(net["component"])
    index = mod1(k, 24)
    prop["SelFluid"] = FLUID_NAMES[index]
    if 25 <= k <= 48
        prop["SysTemp"] = 273.15 + 15.375 + mod(13 * index, 71)
        prop["TrapAir"] = 0.0
        prop["ViscDerFactor"] = 0.75 + 0.5 * mod(index, 2)
    elseif k >= 49
        prop["SysTemp"] = 273.15 + (1, 99, 70.25, 33.5)[k - 48]
        prop["TrapAir"] = 0.02
        prop["ViscDerFactor"] = (0.5, 1.5, 0.8, 1.2)[k - 48]
    end
    result = run_case(case)
    y = result.outputs["net"]
    file = "simscape_lib_fluid_systems_hydraulic_fluid_h_$(lpad(k, 2, '0')).csv"
    rows = readlines(joinpath(dirname(@__DIR__), "data", file))
    ref = reduce(hcat, (parse.(Float64, split(row, ',')) for row in rows[2:end]))
    @test size(y) == (4, 101)
    @test size(ref) == (5, 101)
    @test maximum(abs, result.t - ref[1, :]) < 1e-12
    for (i, signal) in enumerate(("q", "mdot", "pipe_drop", "chamber"))
        target = ref[i + 1, :]
        ratio = maximum(abs, y[i, :] - target) / maximum(abs, target)
        println("FLUID_H $solver $k $signal simscape=$ratio")
        @test ratio < 1e-7
    end
    @test minimum(diff(y[4, :])) > 0
    @test maximum(abs, y[2, :] ./ y[1, :] .- ref[3, 1] / ref[2, 1]) < 1e-8
    fluid = PredefinedHydraulicFluidH(; fluid=Symbol(prop["SelFluid"]), system_temperature_K=prop["SysTemp"],
        air_fraction=prop["TrapAir"], viscosity_factor=prop["ViscDerFactor"]).fluid
    drop = 128 * 6 * fluid.kinematic_viscosity_m2_s .* y[2, :] / (π * 0.01^4)
    @test maximum(abs, drop - y[3, :]) < 1e-7
    if iszero(prop["TrapAir"])
        @test y[4, end] ≈ fluid.bulk_modulus_Pa * 1e-6 / 0.001 rtol=1e-10
    end
end

@testset "505c 유압 유체 24종" begin
    for solver in ("dense", "sparse"), k in 1:52
        @testset "$solver $k" begin
            compare(k, solver)
        end
        flush(stdout)
    end
end

end
