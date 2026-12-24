# 작업 312r: Stepper Motor Driver 2종, Dynamic Load, Magnetic Core를 PC 측정 식과 Simscape 기록에 비교한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "stepper_driver_fixtures.jl"))
include(joinpath(REPO, "benchmarks", "lib_electrical", "dynamic_load_fixtures.jl"))
include(joinpath(REPO, "benchmarks", "lib_electrical", "magnetic_core_fixtures.jl"))

@testset "312r Electrical stepper drivers, Dynamic Load, Magnetic Core" begin
    drivers = ElectricalStepperDriverFixtures
    loads = ElectricalDynamicLoadFixtures
    cores = ElectricalMagneticCoreFixtures

    @testset "1. 매개변수 검사" begin
        @test_throws ArgumentError StepperMotorDriver(; stepping_mode=:quarter)
        @test_throws ArgumentError StepperMotorDriver(; microsteps=3)
        @test_throws ArgumentError StepperMotorDriver(; simulation=:averaged, stepping_mode=:micro)
        @test_throws ArgumentError UnipolarStepperMotorDriver(; stepping_mode=:micro)
        @test_throws ArgumentError DynamicLoad(; load_type=:pulse)
        @test_throws ArgumentError DynamicLoad(; load_type=:ac, initial_window=:last)
        @test_throws ArgumentError MagneticCore(; reversible_coefficient=1)
        @test DynamicLoad() isa DynamicLoadDC
        @test DynamicLoad(; load_type=:ac).minimum_voltage_V == 200
        # 맴돌이 계수 K_e = d²/(2βρ).
        @test isapprox(MagneticCore(; eddy=true).eddy_coefficient, 1e-8 / (2 * 6 * 1.03e-7); rtol=1e-12)
    end

    @testset "2. 직류 부하 전류 (정전력, 저항, 역방향)" begin
        load = DynamicLoad()
        current(v) = NuriNetwork.ee_dynamic_load_current(load, 1000.0, v)
        @test isapprox(current(50.0), 20.0; rtol=1e-12)
        @test isapprox(current(10.0), 10.0 * 1000 / 20^2; rtol=1e-12)
        @test isapprox(current(-5.0), -5e-6; rtol=1e-12)
        # 음의 P는 P_min으로 자른다.
        @test isapprox(NuriNetwork.ee_dynamic_load_current(load, -500.0, 50.0), 1e-3 / 50; rtol=1e-12)
    end

    @testset "3. 단상 부하 창: 시작 페이저로 채우면 첫 주기에도 정상 전류" begin
        frequency_Hz = 60
        network = PhysicalNetwork()
        add_component!(network, "supply", ACVoltageSource(; amplitude_V=300 * sqrt(2), frequency_Hz=frequency_Hz),
            "p", "ground")
        add_component!(network, "i_load", CurrentSensor(), "p", "q")
        add_component!(network, "load", DynamicLoad(; load_type=:ac, initial_window=:initial_phasor), "q", "ground")
        system = BlockSystem()
        add_block!(system, "net", NetworkBlock(network))
        add_block!(system, "active", Constant(1000.0))
        add_block!(system, "reactive", Constant(0.0))
        connect!(system, ("active", 1), ("net", 1))
        connect!(system, ("reactive", 1), ("net", 2))
        result = simulate(system, BDF(; relative_tolerance=1e-8, absolute_tolerance=1e-8); t_end=0.03, n_steps=300)
        times_s = result.t
        expected = (1000 / 300) * sqrt(2) .* sin.(2pi * frequency_Hz .* times_s)
        @test maximum(abs, result.outputs["net"][1, :] .- expected) <= 1e-6 * 1000 / 300
    end

    @testset "4. 구동기 Simscape 기록 ($name)" for name in ("sd_full", "sd_half", "sd_micro", "sd_supply_full",
            "sd_averaged", "su_half")
        record = drivers.record_driver(name)
        times_s = record["t_s"]
        rows = drivers.driver_compare_rows(name, record)
        values = simulate(drivers.driver_system(name), BDF(; relative_tolerance=1e-9, absolute_tolerance=1e-12);
            t_end=times_s[end], n_steps=length(times_s) - 1).outputs["net"]
        for (column, row, sign) in drivers.driver_columns(name)
            scale = max(maximum(abs, record[column]), 1e-6)
            @test maximum(abs, sign .* values[row, rows] .- record[column][rows]) / scale <= 1e-6
        end
    end

    @testset "5. 부하 Simscape 기록 ($name)" for (name, limit) in (("dl_dc_voltage", 1e-9), ("dl_dc_power", 1e-9),
            ("dl_ac_sag", 1e-4), ("dl_3ph_sag", 1e-6))
        record = loads.record_load(name)
        times_s = record["t_s"]
        rows = loads.load_compare_rows(name, record)
        values = simulate(loads.load_system(name), BDF(; relative_tolerance=1e-8, absolute_tolerance=1e-8);
            t_end=times_s[end], n_steps=length(times_s) - 1).outputs["net"]
        for (column, row) in loads.load_columns(name)
            @test maximum(abs, values[row, rows] .- record[column][rows]) / maximum(abs, record[column]) <= limit
        end
    end

    @testset "6. 자심 Simscape 기록 (작은 고리)" begin
        record = cores.record_core("mc_minor")
        times_s = record["t_s"]
        values = simulate(cores.core_system("mc_minor"), BDF(; relative_tolerance=1e-9, absolute_tolerance=1e-9);
            t_end=times_s[end], n_steps=length(times_s) - 1).outputs["net"]
        for (column, row) in cores.core_columns("mc_minor")
            limit = column == "hysteresis_loss_W" ? 1e-4 : 1e-5
            @test maximum(abs, values[row, :] .- record[column]) / maximum(abs, record[column]) <= limit
        end
    end
end
