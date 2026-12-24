# 작업 312y: SPICE NIGBT (Hefner)를 PC 측정 식과 Simscape 기록 (docs/problems/312s-pc-probe.md 4절)에 비교한다.
# 전체 8사례는 benchmarks/lib_electrical/bench_spice_nigbt.jl.

include(joinpath(REPO, "benchmarks", "lib_electrical", "nigbt_fixtures.jl"))

@testset "312y SPICE NIGBT" begin
    solver = BDF(; relative_tolerance=1e-8, absolute_tolerance=1e-10)
    core = SpiceNIGBT().core

    @testset "1. 안쪽 값 (Simscape 기록 sn_out_8 마지막 점)" begin
        record = ElectricalNIGBTFixtures.record_nigbt("sn_out_8")
        i = length(record["t_s"])
        base_V = record["v_bc_V"][i]
        charge_C = record["q_base_C"][i]
        # 기록 Q에서 상태 y를 거꾸로 구한다.
        carrier = charge_C / NuriNetwork.ee_nigbt_charge_per_carrier(core, base_V)
        junction_V = core.thermal_V * log1p(carrier * core.base_doping_m3 / NuriNetwork.EE_NIGBT_INTRINSIC_M3^2)
        @test isapprox(NuriNetwork.ee_nigbt_charge(core, junction_V, base_V), charge_C; rtol=1e-12)
        @test isapprox(NuriNetwork.ee_nigbt_base(core, base_V)[1], record["w_quasi_neutral_m"][i]; rtol=1e-5)
        # V_CE = V_ae + V_ebd + V_bc를 맞추는 I_T가 기록 I_T와 같다.
        total_A, collector_A, base_A, _, mos_A, _ = NuriNetwork.ee_nigbt_currents(core, record["vge_V"][i], base_V,
            record["vce_V"][i] - base_V, 0.0, junction_V, charge_C)
        @test isapprox(total_A, record["ic_A"][i]; rtol=2e-4)
        @test isapprox(collector_A, record["i_css_A"][i]; rtol=2e-4)
        @test isapprox(base_A, record["i_bss_A"][i]; rtol=1e-4)
        @test isapprox(mos_A, record["i_mos_A"][i]; rtol=1e-6)
    end

    @testset "2. 게이트-드레인 전하" begin
        record = ElectricalNIGBTFixtures.record_nigbt("sn_switch_r")
        for i in (150, 700, 2300)
            charges = NuriNetwork.ee_nigbt_charges(core, record["vge_V"][i], record["v_bc_V"][i])
            drain_side_C = charges[1] - core.gate_source_F * record["vge_V"][i]
            @test isapprox(-drain_side_C, record["q_dg_C"][i]; rtol=1e-4)
        end
    end

    @testset "3. 자동 미분 = 차분" begin
        f(x) = NuriNetwork.ee_nigbt_currents(core, x[1], x[2], x[3], x[4], 0.75, 4e-6)
        for x0 in ([8.0, 5.0, 0.2, 1e6], [15.0, 1.0, 0.3, -1e7], [3.0, 200.0, 0.1, 0.0])
            duals = collect(NuriNetwork.seed_duals(Tuple(x0)))
            # 차분 간격: 전압은 1e-6 V, dV_bc/dt는 1 V/s 이상.
            steps = 1e-6 .* max.([1.0, 1.0, 1.0, 1e6], abs.(x0))
            for (k, value) in enumerate(f(duals))
                difference = [(f(x0 .+ (1:4 .== j) .* steps[j])[k] - f(x0 .- (1:4 .== j) .* steps[j])[k]) / (2 * steps[j])
                              for j in 1:4]
                @test isapprox(collect(value.partials), difference; rtol=1e-5, atol=1e-9 * maximum(abs, difference) + 1e-15)
            end
        end
    end

    @testset "4. Simscape 기록: $name" for name in ("sn_out_8", "sn_switch_r")
        errors = ElectricalNIGBTFixtures.nigbt_errors(name, solver)[1]
        for column in keys(errors)
            @test errors[column] <= 2e-4
        end
    end

    @testset "5. 매개변수" begin
        @test isapprox(core.breakdown_V, 5.34e13 * 2e14^-0.75; rtol=1e-12)
        @test isapprox(core.gate_source_F, 6.2e-10; rtol=1e-12)
        @test SpiceNIGBT(; initial_charge_C=1e-5).core.initial_junction_V > 0.6
        @test_throws ArgumentError SpiceNIGBT(; AGD=2e-5)
        @test_throws ArgumentError SpiceNIGBT(; TAU=0)
    end
end

@testset "312y SPICE NIGBT case file keys" begin
    nigbt = NuriNetwork.lane_component_from_params(Dict{String, Any}("name" => "q", "type" => "spice_nigbt",
        "nodes" => ["g", "c", "e"], "TAU" => 2e-6, "NB" => 1e14), "spice_nigbt")
    @test nigbt isa SpiceNIGBT
    @test nigbt.core.lifetime_s == 2e-6
    @test nigbt.core.base_doping_m3 == 1e20
end
