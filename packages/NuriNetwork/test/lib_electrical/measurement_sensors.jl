# 작업 303a: 측정 센서의 포트, 내부 미지수, 출력 수와 케이스 파일 등록을 검증한다.

@testset "303a 측정 센서" begin
    # 부품, 포트 수, 내부 미지수 수, 출력 수.
    components = ((ThreePhaseCurrentSensor(), 6, 3, 3), (ThreePhaseCurrentVoltageSensor(), 6, 3, 6),
        (LineVoltageSensor(), 3, 0, 3), (PhaseVoltageSensor(), 4, 0, 3), (ElectricalPowerSensor(), 4, 1, 1),
        (ThreePhasePowerSensor(), 6, 3, 2))
    for (component, ports, internals, outputs) in components
        @test length(port_domains(component)) == ports
        @test component_internals(component) == internals
        @test component_outputs(component) == outputs
    end
    params = Dict{String, Any}("name" => "p", "type" => "power_sensor", "nodes" => ["a", "b", "b", "ground"])
    @test NuriNetwork.network_component_from_params(params) isa ElectricalPowerSensor
    bad = Dict{String, Any}("name" => "p", "type" => "power_sensor", "nodes" => ["a", "b", "b", "ground"], "k" => 1)
    @test_throws ArgumentError NuriNetwork.network_component_from_params(bad)
end
