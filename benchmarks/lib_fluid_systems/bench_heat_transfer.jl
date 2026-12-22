# 507a MATLAB R2026a의 열교환기 단독 회로. 101시점 두 열유량의 상대오차는 1e-7 미만.
# ode23t의 43·44번은 절대 1e-4 W 이내이며, 같은 회로의 ode15s 58·59번은 같은 상대 기준에 미달한다.
# 58·59번은 해당 실패를 기록하고 해석해 검사를 추가한다. ode23t 60·61번에서 같은 상대 기준을 다시 검사한다.
# 62·63번은 58·59번과 같은 ode15s, 최대 간격 0.0001 s에서 상대 적분 허용치를 1e-13으로 줄였다.
module HeatTransferComparison
using Test
using NuriCore: load_case, run_case
using NuriNetwork
using NuriSystem

const TRANSIENT_CASES = (29, 32, 40, 41, 42, 43, 44)
const SMALL = (0.001, 0.005, 0.01, 0.028125, 0.04, 0.05, 0.05625, 0.09)

function ntu!(part, k)
    c1, hc1, c2, hc2 = 220.0, 600.0, 480.0, 750.0
    if k <= 10
        c1, c2 = ((220,480), (220,-480), (-220,480), (-220,-480), (220,220), (220,-220),
            (480,220), (1,480), (0,480), (220,0))[k]
    elseif k <= 15
        part["hex_type"] = "shell_tube"
        part["shell_num"] = k - 10
        c2 = k == 15 ? 220.0 : c2
    elseif k <= 23
        part["hex_type"] = "cross"
        part["cross_type"] = ("mixed_mixed", "unmixed_unmixed", "mixed_unmixed", "unmixed_mixed")[mod1(k-15,4)]
        if k > 19
            c1, c2 = 480.0, 220.0
        end
    elseif k <= 27
        part["hex_type"] = "table"
        part["NTU_TLU"] = [0.2, 0.75, 1.5, 3]
        part["CR_TLU"] = [0.0, 0.6, 1]
        part["eff_TLU"] = [[0.19,0.17,0.16], [0.53,0.5,0.45], [0.79,0.65,0.57], [0.94,0.86,0.73]]
        c1, c2 = ((220,480), (440,500), (20,70), (2500,2500))[k-23]
    elseif k == 28
        hc1 = 0.0
    elseif k == 33
        for key in ("heat_transfer_area_1", "heat_transfer_area_2", "R_wall", "fouling_factor_1", "fouling_factor_2")
            delete!(part, key)
        end
    elseif k in (34,35)
        part["min_heat_coeff_1"], part["min_heat_coeff_2"] = k == 34 ? (3.5, 7.0) : (10.0, 1.3)
        hc1 = k == 35 ? -5.0 : hc1
    elseif k in (36,37)
        part["heat_transfer_area_1"], part["heat_transfer_area_2"] = 2.5, 4.0
        part["fouling_factor_1"], part["fouling_factor_2"] = k == 36 ? (1e-4,1e-4) : (0.0,0.0)
        part["R_wall"] = k == 36 ? 0.05 : 0.0
        if k == 37
            c1, c2 = -220.0, 220.0
        end
    elseif k == 38
        c1, hc1, c2, hc2 = -460.0, 1.3, 0.02, 100.0
    elseif k == 39
        part["hex_type"] = "shell_tube"
        part["shell_num"] = 2
        c1, c2 = -520.0, 790.0
    elseif 40 <= k <= 44
        c1, c2 = ((510,190), (310,-310), (0,0), (260,0), (0,390))[k-39]
    elseif k >= 45
        c1 = SMALL[k-44]
    end
    if k in TRANSIENT_CASES
        part["wall_thermal_mass"] = true
        part["mass_wall"], part["cp_wall"] = k < 40 ? (0.3,500.0) : (0.12,940.0)
        part["initial_operating_point"] = [355.0, 290.0, c1, hc1, c2, hc2]
    end
    return (c1, hc1, c2, hc2)
end

function sd!(part, k)
    cp1, m1, cp2, m2 = 1000.0, 0.6, 2000.0, 0.75
    if k <= 12
        m1, m2 = (0.1,0.4,0.8,1.2)[cld(k,3)], (0.2,0.5,1.0)[mod1(k,3)]
    elseif k <= 29
        m1, m2 = ((0.6,0.75), (0.28,0.31), (-0.52,0.91), (0.51,-0.91), (-0.52,-0.91), (0.05,0.6),
            (1.6,1.5), (0.7,0.13), (0.003,0.88), (0.6,0.0005), (0,0.5), (0.35,0), (0,0), (0.45,0.43),
            (0.8,0.5), (0.4,0.1), (1.01,0.27))[k-12]
        cp1 = k == 26 ? 20.0 : cp1
        cp2 = k == 27 ? 18.0 : cp2
    elseif 33 <= k <= 44
        m1, m2 = ((0.31,0.215), (0.09,1.3), (1.7,-0.4), (0.25,0.91), (-0.001,-0.002), (0.26,0.32),
            (0.55,0.76), (0.27,0.42), (0.424,0.76), (0.815,0.44), (0.001,0), (0.05,0.2))[k-32]
        if k >= 38
            part["mdot_threshold"] = 0.02
        end
    elseif k >= 45
        m1 = SMALL[k-44]
    end
    return (cp1, m1, cp2, m2)
end

function sine_input!(block, amplitude, bias)
    delete!(block, "value")
    block["type"] = "sine_wave"
    block["amplitude"] = amplitude
    block["bias"] = bias
    block["frequency_SI"] = 1.0
    block["phase"] = 0.0
    return nothing
end

function compare(style, test, solver)
    name = style == "ntu" ? "effectiveness_ntu_heat_transfer" : "specific_dissipation_heat_transfer"
    k = test > 52 ? (TRANSIENT_CASES..., 43, 44, 43, 44)[test-52] : test
    case = load_case(joinpath(@__DIR__, "..", "..", "examples", "lib_fluid_systems", name * ".toml"))
    # 0.01 K 전후의 벽 온도차는 열유량 1 W 미만까지 영향을 준다.
    case.params["simulation"]["relative_tolerance"] = 1e-13
    case.params["simulation"]["absolute_tolerance"] = 1e-14
    net = case.params["block"][end]
    net["linear_solver"] = solver
    components = net["component"]
    components[1]["temperature"], components[2]["temperature"] =
        k == 30 ? (290.0,355.0) : k == 31 ? (315.0,315.0) : (355.0,290.0)
    inputs = style == "ntu" ? ntu!(components[end], k) : sd!(components[end], k)
    for j in 1:4
        block = case.params["block"][j]
        if k == 32 && j == 2
            sine_input!(block, 0.3 * inputs[j], inputs[j])
        else
            block["value"] = inputs[j]
        end
    end
    result = run_case(case)
    outputs = result.outputs["net"]
    file = "simscape_lib_fluid_systems_heat_transfer_$(style)_$(lpad(test, 2, '0')).csv"
    rows = readlines(joinpath(dirname(@__DIR__), "data", file))
    reference = reduce(hcat, (parse.(Float64, split(row, ',')) for row in rows[2:end]))
    @test size(reference) == (3, 101)
    @test size(outputs) == (2, 101)
    @test maximum(abs, result.t - reference[1, :]) < 1e-12
    for i in 1:2
        expected = reference[i+1, :]
        error = maximum(abs, outputs[i, :] - expected)
        scale = maximum(abs, expected)
        if scale < 1e-10
            @test error < 1e-10
        elseif style == "ntu" && test in (43,44)
            println("HEAT $style $solver $test Q$i absolute_W=$error")
            @test error < 1e-4
        else
            ratio = error / scale
            println("HEAT $style $solver $test Q$i simscape=$ratio")
            if style == "ntu" && test >= 58
                # 한쪽 열용량 유량이 0이면 벽을 통과하는 Q가 0이므로 감쇠율을 독립적으로 안다.
                rate = i == 1 ? 260.0 : 390.0
                conductance = i == 1 ? 1 / (1/900 + 0.0002) : 1 / (1/675 + 0.0001)
                decay = rate * (1 - exp(-conductance / (rate + 0.05625))) / 56.4
                offset = 0.05625
                fraction = offset / (rate + offset)
                initial = (i == 1 ? 1 : -1) * offset * (1 + 1/(1+fraction)) / 2 * 65 * rate / (rate+offset)
                @test abs(expected[1] - initial) < 1e-9
                exact = initial .* exp.(-decay .* reference[1, :])
                @test maximum(abs, outputs[i, :] - exact) / scale < 1e-8
                error_ref = abs.(expected - exact) ./ scale
                if test in (58,59)
                    @test argmax(error_ref) == 2
                    @test maximum(error_ref) > 1e-7
                    # 해석해 오차가 1e-8 이내인 모든 계산은 역삼각부등식상 이 참조와 1e-7보다 멀다.
                    @test maximum(error_ref) - 1e-8 > 1e-7
                    @test_broken ratio < 1e-7
                else
                    @test maximum(error_ref) < 1e-7
                    @test ratio < 1e-7
                    if test in (62,63)
                        println("HEAT ode15s $test Q$i reference_exact=$(maximum(error_ref))")
                    end
                end
            else
                @test ratio < 1e-7
            end
        end
    end
    if style == "sd" || k ∉ TRANSIENT_CASES
        @test maximum(abs, outputs[1, :] + outputs[2, :]) < 1e-9
    end
end

@testset "507a 유용도·비방열량 열교환기" begin
    for solver in ("dense","sparse"), style in ("ntu","sd"), k in 1:(style == "ntu" ? 63 : 52)
        @testset "$solver $style $k" begin
            compare(style, k, solver)
        end
        flush(stdout)
    end
end

end
