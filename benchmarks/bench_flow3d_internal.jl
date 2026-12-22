# 115. 내부 유동: STEP 관의 압력 강하를 해석해와, 갈라진 관을 OpenFOAM과 비교한다.
# 관의 벽은 격자와 맞지 않는다. 포트는 STEP 면 번호로 고른다.
module InternalFlowBenchmark

using NuriFlow3D
using NuriGeometry
using Printf
using Test

const DIAMETER = 0.01
const VISCOSITY = 1e-6
const DENSITY = 1000.0
step_faces(name) = boundary_faces(read_step(joinpath(@__DIR__, "..", "examples", "step", name); tolerance_m=2e-6))

# 원형 관의 압력 기울기 dp/ds = 32 μ U/D² (Pa/m)
poiseuille_gradient(velocity) = 32 * DENSITY * VISCOSITY * velocity / DIAMETER^2

function solve_ports(catalog, ports, cells, velocity)
    region = FluidRegion(catalog, ports)
    simulation = InternalFlowSimulation(region, DIAMETER / cells; nu=VISCOSITY, density=DENSITY,
                                        reference_velocity=velocity, reference_length=DIAMETER)
    status = run_until_steady!(simulation; end_time=400.0)
    return simulation, status
end

# I1: 축이 x인 관, Re 5
function straight_pipe(catalog, cells)
    velocity = 5 * VISCOSITY / DIAMETER
    ports = [FlowPort("in", catalog, [3]; velocity=velocity, profile=:developed), FlowPort("out", catalog, [2]; pressure=0.0)]
    simulation, status = solve_ports(catalog, ports, cells, velocity)
    drop = port_pressure(simulation, 1) - port_pressure(simulation, 2)
    return (steady=status.steady, error=drop / (poiseuille_gradient(velocity) * 0.04) - 1)
end

# I2: 축이 (2, 1, 0) 방향인 관, Re 2. 가운데 부분의 압력 기울기를 축 위의 두 점에서 잰다.
function tilted_pipe(catalog, cells)
    velocity = 2 * VISCOSITY / DIAMETER
    cosine = 2 / sqrt(5)
    port_face(side) = findfirst(face -> face.kind == "plane" && side * face.direction[1] > 0.9, catalog.faces)
    ports = [FlowPort("in", catalog, [port_face(-1)]; velocity=velocity * cosine, profile=:developed),
             FlowPort("out", catalog, [port_face(1)]; pressure=0.0)]
    simulation, status = solve_ports(catalog, ports, cells, velocity)
    drop = DENSITY * (pressure_at(simulation, (0.013, 0.0065, 0.0)) - pressure_at(simulation, (0.027, 0.0135, 0.0)))
    return (steady=status.steady, error=drop / (poiseuille_gradient(velocity) * 0.014 / cosine) - 1)
end

# I3: 갈라진 관, Re 100, 두 출구의 압력이 같다. 기준: OpenFOAM icoFoam (`benchmarks/openfoam/tee.sh`, 칸 0.33 mm)
const TEE_PRESSURE_DROP = 0.10933
const TEE_BRANCH_SHARE = 0.26059

function pipe_tee(catalog, cells)
    velocity = 100 * VISCOSITY / DIAMETER
    ports = [FlowPort("in", catalog, [2]; velocity=velocity, profile=:developed), FlowPort("main", catalog, [3]; pressure=0.0),
             FlowPort("branch", catalog, [5]; pressure=0.0)]
    simulation, status = solve_ports(catalog, ports, cells, velocity)
    flow_rates = [port_flow_rate(simulation, number) for number in 1:3]
    return (steady=status.steady, drop=port_pressure(simulation, 1) - port_pressure(simulation, 2),
            share=-flow_rates[3] / flow_rates[1], balance=abs(sum(flow_rates)) / flow_rates[1])
end

@testset "115. 내부 유동" begin
    pipe = step_faces("straight_pipe.step")
    errors = map((8.0, 12.3, 16.0)) do cells
        result = straight_pipe(pipe, cells)
        @printf("INTERNAL_FLOW I1 pipe D/h=%.1f pressure_drop_error=%.4f\n", cells, result.error)
        @test result.steady
        abs(result.error)
    end
    @test errors[1] > errors[2] > errors[3]
    @test errors[1] < 0.03
    @test errors[3] < 0.01

    tilted = step_faces("tilted_pipe.step")
    for cells in (8.0, 12.3)
        result = tilted_pipe(tilted, cells)
        @printf("INTERNAL_FLOW I2 tilted pipe D/h=%.1f gradient_error=%.4f\n", cells, result.error)
        @test result.steady
        @test abs(result.error) < 0.03
    end

    result = pipe_tee(step_faces("pipe_tee.step"), 12.0)
    @printf("INTERNAL_FLOW I3 tee D/h=12 drop=%.5f Pa (%.2f%%) branch_share=%.4f (%.2f%%) balance=%.1e\n", result.drop,
            100 * (result.drop / TEE_PRESSURE_DROP - 1), result.share, 100 * (result.share / TEE_BRANCH_SHARE - 1), result.balance)
    @test result.steady
    @test result.drop ≈ TEE_PRESSURE_DROP rtol = 0.03
    @test result.share ≈ TEE_BRANCH_SHARE rtol = 0.03
    @test result.balance < 1e-5
end

end
