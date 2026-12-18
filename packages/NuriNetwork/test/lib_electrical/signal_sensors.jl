# 작업 303e: 신호형 센서의 포트, 출력 식, 매개변수 검사, 등록을 검증한다.

@testset "303e Electrical 신호형 센서" begin
    @testset "1. 포트와 상태" begin
        @test component_internals(PSSensor()) == 1
        @test component_internals(PSSensor(; output_type=:current)) == 0
        @test port_domains(Gyro()) == (MechanicalRotational, Electrical, Electrical)
        @test component_states(Gyro()) == 0
        @test component_states(Gyro(; dynamics=true)) == 1
        @test port_domains(Accelerometer()) == (MechanicalTranslational, Electrical, Electrical)
        @test component_states(Accelerometer()) == 1
        @test component_inputs(ProximitySensor()) == 2
        @test guard_directions(ProximitySensor()) == (1,)
    end

    @testset "2. 출력 식" begin
        sensor = PSSensor(; gain=2, offset=1, maximum_output=4, minimum_output=0.5)
        @test ps_sensor_output(sensor, 1.0) == 3.0
        @test ps_sensor_output(sensor, 5.0) == 4.0
        @test ps_sensor_output(sensor, -5.0) == 0.5
        # Gyro: 12.5 mV/(deg/s). 40 deg/s에서 2.5 + 0.5 V.
        gyro = Gyro()
        @test rate_sensor_voltage_V(gyro, deg2rad(40))[1] ≈ 3.0
        @test rate_sensor_voltage_V(gyro, deg2rad(400))[1] == 4.0
        # Accelerometer: 1000 mV/g.
        accelerometer = Accelerometer()
        @test rate_sensor_voltage_V(accelerometer, 9.80665)[1] ≈ 3.5
        @test accelerometer.initial_state == 0.0
        proximity = ProximitySensor()
        @test sensing_distance_m(proximity, 0.0) ≈ 0.01
        @test sensing_distance_m(proximity, 0.0125) ≈ 0.0065
        @test sensing_distance_m(proximity, 0.1) == 0.0
    end

    @testset "3. 매개변수 검사" begin
        @test_throws ArgumentError PSSensor(; output_type=:power)
        @test_throws ArgumentError PSSensor(; output_type=:resistor, minimum_output=0)
        @test_throws ArgumentError PSSensor(; minimum_output=6)
        @test_throws ArgumentError RateVoltageSensor(; measure_acceleration=true, dynamics=false)
        @test_throws ArgumentError Gyro(; bandwidth_Hz=0)
        @test_throws ArgumentError ProximitySensor(; radial_offsets_m=[0.0, -1.0], sensing_distances_m=[0.0, 1.0])
        @test_throws ArgumentError ProximitySensor(; radial_offsets_m=[0.0], sensing_distances_m=[0.0])
    end

    @testset "4. 케이스 파일 등록" begin
        params = Dict{String, Any}("name" => "ps", "type" => "ps_sensor", "nodes" => ["a", "ground"],
            "output_type" => "current", "A" => 3)
        @test NuriNetwork.network_component_from_params(params).output_type === :current
        gyro = Dict{String, Any}("name" => "g", "type" => "gyro", "nodes" => ["r", "a", "ground"], "dynamics" => true)
        @test NuriNetwork.network_component_from_params(gyro).dynamics
    end
end
