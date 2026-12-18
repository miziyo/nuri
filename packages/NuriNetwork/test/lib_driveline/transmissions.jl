# 작업 205: Driveline 변속기의 클러치 표 행, 예약 클러치 한계, 합성 부품 구성을 검증한다.

@testset "205 Driveline 변속기" begin
    @testset "1. 클러치 표 행" begin
        # 행 순서: 최고단 … 1단, 후진, 중립.
        @test transmission_schedule_row(1, 10) == 10
        @test transmission_schedule_row(10, 10) == 1
        @test transmission_schedule_row(-1, 10) == 11
        @test transmission_schedule_row(0, 10) == 12
        # 자르고 내림한다.
        @test transmission_schedule_row(12.5, 10) == 1
        @test transmission_schedule_row(-3, 4) == 5
        @test transmission_schedule_row(2.9, 4) == 3
        @test transmission_schedule_row(0.5, 4) == 6
    end

    @testset "2. 예약 클러치" begin
        schedule = [1.0, 0.0, 1.0]
        clutch = ScheduledClutch(; schedule, top_gear=1, load_gain=1e5, torque_per_load_m=0.002,
            threshold_load=100, static_coefficient=0.35, kinetic_coefficient=0.3, initial_gear=-1)
        @test port_domains(clutch) == (MechanicalRotational, MechanicalRotational)
        @test component_inputs(clutch) == 1
        @test component_states(clutch) == 1
        # 처음 기어 −1 (후진 행 2)의 표 값 0.
        @test initial_states(clutch) == [0.0]
        brake = ScheduledClutch(; schedule, top_gear=1, load_gain=1e5, torque_per_load_m=0.002,
            threshold_load=100, static_coefficient=0.35, kinetic_coefficient=0.3, grounded=true)
        @test port_domains(brake) == (MechanicalRotational,)
        @test initial_states(brake) == [1.0]
        @test_throws ArgumentError ScheduledClutch(; schedule=[1.0], top_gear=1, load_gain=1,
            torque_per_load_m=1, threshold_load=0, static_coefficient=0.4, kinetic_coefficient=0.3)
        @test_throws ArgumentError ScheduledClutch(; schedule, top_gear=1, load_gain=1,
            torque_per_load_m=1, threshold_load=0, static_coefficient=0.2, kinetic_coefficient=0.3)
        @test_throws ArgumentError ScheduledClutch(; schedule, top_gear=1, load_gain=0,
            torque_per_load_m=1, threshold_load=0, static_coefficient=0.4, kinetic_coefficient=0.3)
        @test port_domains(CaseReference()) == (MechanicalRotational,)
    end

    @testset "3. 변속기 구성" begin
        @test transmission_clutch_count(TenSpeedTransmission()) == 6
        @test transmission_clutch_count(FourSpeedCRCRTransmission()) == 5
        @test transmission_clutch_count(FourSpeedRavigneauxTransmission()) == 5
        @test transmission_clutch_count(SixSpeedLepelletierTransmission()) == 5
        @test transmission_clutch_count(SevenSpeedLepelletierTransmission()) == 6
        @test transmission_clutch_count(EightSpeedTransmission()) == 5
        ten_speed = TenSpeedTransmission()
        @test composite_port_domains(ten_speed) == (MechanicalRotational, MechanicalRotational)
        # 유성 기어 4개 (맞물림 2개씩), 관성 2개, 클러치 6개.
        @test length(composite_parts(ten_speed)) == 16
        network = PhysicalNetwork()
        indices = add_component!(network, "tx", ten_speed, "b", "f")
        @test length(indices) == 16
    end
end
