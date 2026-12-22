# 507b R2026a의 기체와 열액체 유로. 신호별 최대 참조 크기 대비 10⁻⁶, 영 신호는 별도 절대 기준이다.
module ChannelReference
using NuriCore: load_case, run_case
using Test
using NuriNetwork
using NuriSystem

function channel_case(domain, k, solver)
    liquid = domain == "TL"
    specific = k in 5:8 || k in 25:34 || k in 41:44 || k in 57:62
    name = (specific ? "specific_dissipation_" : "") * "heat_exchanger_interface_" * lowercase(domain)
    case = load_case(joinpath(@__DIR__, "..", "..", "examples", "lib_fluid_systems", name * ".toml"))
    net = only(case.params["block"])
    net["linear_solver"] = solver
    parts = Dict(part["name"] => part for part in net["component"])
    channel = parts["channel"]
    pressure = [specific ? 209000.0 : 201000.0, 200000.0]
    temperatures = [325.0,305.0]
    area = 0.01
    power = 300.0
    if k in (2,6)
        reverse!(pressure)
    elseif k in (3,7)
        power = -200.0
    elseif k in (4,8)
        power = 0.0
        temperatures .= 293.15
    elseif k == 9
        channel["heat_transfer_spec"] = "gnielinski"
    elseif 10 <= k <= 15
        channel["pressure_loss_spec"] = ("haaland","tabulated_darcy","tabulated_euler")[mod1(k-9,3)]
        if k >= 13
            pressure .= (200000,200300)
            channel["heat_transfer_spec"] = "gnielinski"
        end
    elseif 16 <= k <= 19
        channel["heat_transfer_spec"] = iseven(k) ? "tabulated_colburn" : "tabulated_nusselt"
        if k >= 18
            pressure .= (200000,200100)
            channel["length_heat"] = 0.7
            channel["heat_transfer_area"] = 0.6
        end
    elseif k == 20
        channel["pressure_loss_coeff"] = 3.4
        channel["heat_coeff"] = 517.0
    elseif k == 21
        area = 0.004
        channel["min_flow_area"] = area
        channel["Dh_press"] = 0.05
    elseif k == 22
        channel["T_nominal"] = 311.0
        channel["p_nominal"] = 190000.0
    elseif k in (23,24,33,34)
        pressure[1] = 2e5
        if k in (23,33)
            temperatures .= 293.15
        end
    elseif 25 <= k <= 30
        pressure[1] = 2e5 + (3000,6000,12000,14000,18000,21000)[k-24]
    elseif k == 31
        channel["T_ref_in"] = 318.0
        channel["p_ref_in"] = 170000.0
    elseif k == 32
        channel["mdot_dp_TLU"] = [0.01,0.25,0.45,2,5]
        channel["p_diff_TLU"] = [100,8000,13000,44000,100000]
    elseif 35 <= k <= 44
        # 압력의 빠른 과도 응답을 포함한다. TL에는 음해법을 사용한다.
        if liquid
            case.params["simulation"]["method"] = "bdf"
        else
            case.params["simulation"]["maximum_step"] = 2e-5
        end
        initial = sum(pressure) / 2
        if k in (36,42)
            reverse!(pressure)
        elseif k in (37,43)
            initial = 0.25 * pressure[1] + 0.75 * pressure[2]
        elseif k in (38,44)
            initial = 0.75 * pressure[1] + 0.25 * pressure[2]
            temperatures .= (307,322)
        elseif k == 39
            channel["heat_transfer_spec"] = "gnielinski"
        elseif k == 40
            channel["pressure_loss_spec"] = "haaland"
        end
        channel["dynamic_compressibility"] = true
        channel[liquid ? "p0" : "p_init"] = initial
    elseif 45 <= k <= 52
        pressure[1] = 2e5 + (2,8,25,60,90,130,240,350)[k-44]
        channel["pressure_loss_coeff"] = liquid ? 100.0 : 500.0
        channel["heat_transfer_spec"] = "gnielinski"
        power = 12.0
    elseif 53 <= k <= 56
        temperatures .= (301,309)
        pressure .= (200000,200500)
        channel["heat_transfer_area"] = 0.55
        channel["length_heat"] = 1.25
        if k in (53,54)
            channel["heat_transfer_spec"] = "gnielinski"
            if k == 54
                channel["pressure_loss_spec"] = "haaland"
                channel["roughness"] = 1e-4
                channel["length_press"] = 2.0
                channel["Dh_press"] = 0.08
            end
        elseif k == 55
            channel["heat_transfer_spec"] = "tabulated_colburn"
            channel["Re_Colburn_TLU"] = [100,1e5,2e6]
            channel["Colburn_factor_TLU"] = [0.02,0.01,0.002]
        else
            channel["heat_transfer_spec"] = "tabulated_nusselt"
            channel["Re_Nu_TLU"] = [100,1e5,2e6]
            channel["Pr_Nu_TLU"] = [0.5,8]
            channel["Nu_TLU"] = [[1,10],[250,375],[1500,2100]]
        end
    elseif 57 <= k <= 62
        pressure[1] = 2e5 + (80,200,1500,2400,7400,15000)[k-56]
        channel["mdot_threshold"] = 0.05
    elseif k == 63
        channel["pressure_loss_spec"] = "tabulated_darcy"
        channel["Re_friction_TLU"] = [50,1e5,2e6]
        channel["friction_factor_TLU"] = [0.3,0.07,0.03]
    elseif k == 64
        channel["pressure_loss_spec"] = "tabulated_euler"
        channel["Re_Euler_TLU"] = [50,1e5,2e6]
        channel["Euler_TLU"] = [1.1,0.8,0.2]
    end
    for (i, key) in enumerate(("supply","sink"))
        part = parts[key]
        part["reservoir_pressure"] = pressure[i]
        part["reservoir_temperature"] = temperatures[i]
        part[liquid ? "area" : "area_A"] = area
    end
    parts["heat"]["heat_flow"] = power
    return case
end

function compare(domain, k, solver)
    case = channel_case(domain, k, solver)
    result = run_case(case)
    y = result.outputs["net"]
    file = "simscape_lib_fluid_systems_heat_interfaces_$(domain)_$(lpad(k,2,'0')).csv"
    rows = readlines(joinpath(dirname(@__DIR__), "data", file))
    signals = split(first(rows), ',')[2:end]
    ref = reduce(hcat, (parse.(Float64, split(row, ',')) for row in rows[2:end]))
    @test size(y) == (9,101)
    @test size(ref) == (10,101)
    @test maximum(abs, result.t - ref[1,:]) < 1e-12
    for (i, signal) in enumerate(signals)
        expected = ref[i+1,:]
        scale = maximum(abs, expected)
        error = maximum(abs, y[i,:] - expected)
        if scale < 1e-10
            println("CHANNEL $domain $solver $k $signal absolute=$error")
            @test error < 1e-10
        elseif startswith(signal, "phi") && scale < 0.1
            println("CHANNEL $domain $solver $k $signal W=$error")
            @test error < 1e-8
        else
            ratio = error / scale
            println("CHANNEL $domain $solver $k $signal simscape=$ratio")
            @test ratio < 1e-6
        end
    end
    if k < 35 || k > 44
        @test maximum(abs, y[1,:] + y[3,:]) < 1e-9
    end
end

@testset "507b 기체·열액체 열교환기 유로" begin
    for solver in ("dense","sparse"), domain in ("G","TL"), k in 1:64
        @testset "$domain $solver $k" begin
            compare(domain, k, solver)
        end
        flush(stdout)
    end
end

end
