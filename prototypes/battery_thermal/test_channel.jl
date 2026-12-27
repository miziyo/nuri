# 단순한 물길의 정상 열수지, 무부하, 유속 변화와 전지 부하를 함께 확인한다.
using Test
using TOML
using NuriCore
include("channel.jl")
using .ChannelModule

function evaluate_channel(output, label; current_A=-12.0, speed_m_s=0.01, spacing_m=0.002)
    source = NuriCore.load_case(joinpath(@__DIR__, "series4.toml"))
    layout = TOML.parsefile(joinpath(@__DIR__, "channel_layout.toml"))
    source.params["block"][1]["component"][1]["i0"] = current_A
    input = channel_case(source, layout; speed_m_s=speed_m_s, spacing_m=spacing_m)
    @test !haskey(input.solid, "boundary")
    @test !haskey(input.solid["part"][end], "boundary")
    @test length(input.power_W) == 4
    @test !haskey(input.solid["part"][end]["geometry"], "shapes")
    @test sum(values(input.power_W)) ≈ current_A^2 * 0.034
    summary = solve_channel(input).summary
    output_path = joinpath(output, label * ".toml")
    open(stream -> TOML.print(stream, summary; sorted=true), output_path, "w")
    println(label, " ", summary["input_W"], " W ", summary["outlet_K"], " K ", summary["fluid_balance_W"],
        " W ", summary["solid_balance_W"], " W ", summary["wall_gap_K"], " K")
    flush(stdout)
    water_W = 1000 * 4200 * summary["flow_m3_s"] * (summary["outlet_K"] - summary["inlet_K"])
    @test abs(water_W - summary["input_W"]) < 1e-4
    @test abs(summary["source_W"] - summary["input_W"]) < 1e-9
    @test abs(summary["wall_heat_W"] - summary["input_W"]) < 1e-5
    @test abs(summary["fluid_balance_W"]) < 1e-5
    @test abs(summary["solid_balance_W"]) < 1e-5
    @test summary["max_contact_error_W"] < 1e-6
    @test summary["spread_error"] < 1e-10
    @test summary["wall_gap_K"] < 1e-5
    @test abs(summary["continuity_after_m3_s"]) < 1e-9 * summary["flow_m3_s"]
    @test abs(summary["continuity_after_m3_s"]) <= abs(summary["continuity_before_m3_s"])
    @test summary["divergence_after_s_inv"] < summary["divergence_before_s_inv"]
    @test isapprox(summary["wall_area_m2"], π * 0.010 * 0.040; rtol=0.002)
    @test isapprox(summary["flow_m3_s"], π * 0.005^2 * speed_m_s; rtol=0.002)
    if current_A != 0
        @test summary["parts"][argmax(summary["peak_K"])] == "C03"
        @test summary["outlet_K"] > summary["inlet_K"]
    end
    return summary
end

function test_channel(output)
    if ispath(output)
        throw(ArgumentError("시험 결과를 기록할 새 폴더를 지정하세요."))
    end
    mkpath(output)
    @testset "물길과 전지의 정상 연성" begin
        base = evaluate_channel(output, "nominal")
        idle = evaluate_channel(output, "idle"; current_A=0.0)
        fast = evaluate_channel(output, "fast"; speed_m_s=0.02)
        half = evaluate_channel(output, "half"; current_A=-6.0)
        fine = evaluate_channel(output, "fine"; spacing_m=0.001)
        @test maximum(abs, idle["peak_K"] .- 298.15) < 1e-5
        @test abs(idle["outlet_K"] - 298.15) < 1e-5
        @test fast["outlet_K"] < base["outlet_K"]
        @test maximum(fast["peak_K"]) < maximum(base["peak_K"])
        @test isapprox((base["outlet_K"] - 298.15) / (fast["outlet_K"] - 298.15), 2.0; rtol=0.002)
        @test isapprox(half["input_W"], base["input_W"] / 4)
        @test maximum(abs, (base["peak_K"] .- 298.15) .- 4 .* (half["peak_K"] .- 298.15)) < 1e-4
        @test maximum(abs, fine["peak_K"] .- base["peak_K"]) < 1.0
    end
end

test_channel(only(ARGS))
