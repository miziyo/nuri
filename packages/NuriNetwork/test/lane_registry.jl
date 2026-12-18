# 작업 폴더 부품 등록 (register_network_component!)이 케이스 파일 경로에서 동작하는지 확인한다.

@testset "작업 폴더 부품 등록" begin
    kind = "lane_registry_test_resistor"
    if !haskey(NuriNetwork.LANE_COMPONENT_TYPES, kind)
        register_network_component!(kind, Resistor, (R=:resistance_Ohm,))
    end
    params = Dict{String, Any}("name" => "R1", "type" => kind, "nodes" => ["a", "ground"], "R" => 50.0)
    component = NuriNetwork.network_component_from_params(params)
    @test component isa Resistor
    @test component.resistance_Ohm == 50.0

    unknown = Dict{String, Any}("name" => "R1", "type" => kind, "nodes" => ["a", "ground"], "C" => 1.0)
    @test_throws ArgumentError NuriNetwork.network_component_from_params(unknown)
    @test_throws ArgumentError register_network_component!(kind, Resistor, (R=:resistance_Ohm,))
    @test_throws ArgumentError register_network_component!("resistor", Resistor, (R=:resistance_Ohm,))
end
