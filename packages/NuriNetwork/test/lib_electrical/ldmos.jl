# 작업 312x: N-Channel, P-Channel LDMOS FET를 PC 측정 식과 Simscape 기록 (docs/problems/312s-pc-probe.md 3절)에 비교한다.
# 전체 14사례는 benchmarks/lib_electrical/bench_ldmos.jl.

include(joinpath(REPO, "benchmarks", "lib_electrical", "ldmos_fixtures.jl"))

@testset "312x LDMOS FET" begin
    solver = BDF(; relative_tolerance=1e-8, absolute_tolerance=1e-10)
    core = NChannelLDMOS().core

    @testset "1. 정적 전류 (Simscape 기록 한 점)" begin
        # ln_out_8 기록 점: V_g = 9.05 − 1.05, V_S'B 8.3e-4, V_KB 0.165, V_D'B 1.0686, I = 8.3471 A.
        @test isapprox(NuriNetwork.ee_ldmos_channel_A(core, 9.05 - 1.05, 0.00083471, 0.16502), 8.3471; rtol=5e-4)
        @test isapprox(NuriNetwork.ee_ldmos_drift_A(core, 8.0, 0.16502, 1.0686), 8.3471; rtol=5e-4)
        @test NuriNetwork.ee_ldmos_channel_A(core, 5.0, 0.0, 0.0) == 0
        # 바디 다이오드.
        @test isapprox(NuriNetwork.ee_ldmos_diode_A(core, 0.6), 1e-13 * expm1(0.6 / core.thermal_V); rtol=1e-12)
    end

    @testset "2. 전하 (Simscape 기록 Q/C_ox)" begin
        charge_core = LDMOSFET(; ElectricalLDMOSFixtures.CHANNEL_CHARGE...).core
        record = ElectricalLDMOSFixtures.record_ldmos("ln_charge")
        gate_error = 0.0
        drain_error = 0.0
        for i in 2:length(record["t_s"])
            q = NuriNetwork.ee_ldmos_charges(charge_core, record["vgb_minus_vfb_V"][i] - 1.05, record["vdb_V"][i],
                record["vkb_V"][i]) ./ 1600e-12
            gate_error = max(gate_error, abs(q[1] - record["qg_per_cox_V"][i]))
            drain_error = max(drain_error, abs(q[2] + q[3] - record["qd_per_cox_V"][i]))
        end
        # 공핍 영역 (V_g ≈ 1 V)의 표면 전위 평활 차이 1.4 mV가 가장 크다 (보고서).
        @test gate_error < 2e-3
        @test drain_error < 1e-3
    end

    @testset "3. 드리프트 산화막 전하" begin
        φ = 0.95
        # 두 끝이 바디 전위이면 PC 측정 (V_a, 0, V_a + φ).
        for (gate_V, expected) in ((2.0, 2.0), (-0.5, 0.0), (-3.0, -2.05))
            k_part, drain_part = NuriNetwork.ee_ldmos_drift_oxide_V(gate_V, 0.0, 0.0, φ)
            @test isapprox(k_part + drain_part, expected; atol=2e-3)
        end
        # 한쪽 끝만 축적이면 그 끝의 몫만 남는다.
        k_part, drain_part = NuriNetwork.ee_ldmos_drift_oxide_V(3.0, 1.0, 5.0, φ)
        @test isapprox(k_part, 1.0; atol=1e-3)
        @test abs(drain_part) < 1e-3
    end

    @testset "4. 자동 미분 = 차분" begin
        f(x) = (NuriNetwork.ee_ldmos_channel_A(core, x[1], x[2], x[3]), NuriNetwork.ee_ldmos_drift_A(core, x[1], x[3], x[4]),
            NuriNetwork.ee_ldmos_charges(core, x[1], x[4], x[3])...)
        for x0 in ([-0.755, 0.0, 0.0, 0.0], [4.0, 0.0, 0.5, 2.0], [8.0, 0.01, 3.0, 4.2], [2.9, 0.0, 3.0, 3.05])
            duals = collect(NuriNetwork.seed_duals(Tuple(x0)))
            for (k, value) in enumerate(f(duals))
                step = 1e-6
                difference = [(f(x0 .+ (1:4 .== j) .* step)[k] - f(x0 .- (1:4 .== j) .* step)[k]) / (2step) for j in 1:4]
                @test isapprox(collect(value.partials), difference; rtol=1e-5, atol=1e-9 * maximum(abs, difference) + 1e-20)
            end
        end
    end

    @testset "5. Simscape 기록: $name" for name in ("ln_out_8", "lp_out_5", "ln_diode")
        errors = ElectricalLDMOSFixtures.ldmos_errors(name, solver)[1]
        @test errors["id_A"] <= 5e-3
        @test errors["vds_V"] <= 5e-3
        @test errors["ig_A"] <= 1e-2
    end

    @testset "6. 온도와 매개변수 검사" begin
        hot = NChannelLDMOS(; temperature_K=398.15).core
        ratio = 398.15 / 298.15
        @test hot.channel_beta_A_V2 ≈ 11.6 * ratio^-1.3
        @test hot.channel_flatband_V ≈ -1.05 + 0.05
        @test hot.drift_resistance_Ohm ≈ 0.1 * ratio^-0.95
        @test PChannelLDMOS().core.polarity == -1
        @test_throws ArgumentError LDMOSFET(; polarity=:x)
        @test_throws ArgumentError NChannelLDMOS(; channel_oxide_F=0.0)
    end
end

@testset "312x LDMOS case file keys" begin
    ldmos = NuriNetwork.lane_component_from_params(Dict{String, Any}("name" => "q", "type" => "p_channel_ldmos",
        "nodes" => ["g", "d", "s"], "drift_oxide_F" => 5e-10, "temperature_K" => 350.0), "p_channel_ldmos")
    @test ldmos isa LDMOSFET
    @test ldmos.core.polarity == -1
    @test ldmos.core.drift_oxide_F == 5e-10
end
