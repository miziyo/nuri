# 504c 수위 표, 입구별 수두와 동압, 질량·엔탈피 보존을 센서 출력과 별개로 검증한다.
using NuriNetwork: LocalView, NetworkPoint, evaluate!

@testset "504c 등온 액체·열액체 탱크" begin
    for model in (TankIL, TankTL)
        @test_throws ArgumentError model(; inlet_heights_m=Float64[], inlet_areas_m2=Float64[])
        @test_throws ArgumentError model(; inlet_heights_m=[0.0, 0.1])
        @test_throws ArgumentError model(; inlet_heights_m=zeros(7), inlet_areas_m2=ones(7))
        @test_throws ArgumentError model(; inlet_heights_m=[-0.1])
        @test_throws ArgumentError model(; inlet_areas_m2=[0.0])
        @test_throws ArgumentError model(; inlet_areas_m2=[Inf])
        @test_throws ArgumentError model(; tank_area_m2=0.0)
        @test_throws ArgumentError model(; gravity_m_s2=-1.0)
        @test_throws ArgumentError model(; pressure_spec=:unsupported)
        @test_throws ArgumentError model(; initial_level_m=0.05)
        @test_throws ArgumentError model(; initial_level_m=0.1)
        @test_throws ArgumentError model(; initial_level_m=0, level_check=:none)
        @test_throws ArgumentError model(; initial_level_m=11, capacity_check=:error)
        @test_throws ArgumentError model(; capacity_check=:ignore)
        @test_throws ArgumentError model(; levels_m=[0.0, 1.0])
        @test_throws ArgumentError model(; levels_m=[0.1, 1.0], volumes_m3=[0.0, 0.3])
        @test_throws ArgumentError model(; levels_m=[0.0, 0.0], volumes_m3=[0.0, 0.3])
        @test_throws ArgumentError model(; levels_m=[0.0, 2.0], volumes_m3=[0.0, 0.0])
        @test_throws ArgumentError model(; levels_m=[0.0, 1.0], volumes_m3=[0.0, 1.0, 2.0])
        @test_throws ArgumentError model(; levels_m=0, volumes_m3=[0.0, 0.3])
        @test_throws ArgumentError model(; initial_level_m=NaN)
        for level in (0.1, 0.4, 0.5, 0.9, 1.0, 1.4)
            tank = model(; levels_m=[0, 0.5, 1], volumes_m3=[0, 1, 3], initial_level_m=level,
                inlet_heights_m=[0.0])
            volume = level <= 0.5 ? 2 * level : 4 * level - 1
            @test tank.shape.initial_volume_m3 ≈ volume
            @test NuriNetwork.tank_inventory(tank.shape, volume * 850, 850.0)[2] ≈ level
            @test NuriNetwork.component_inputs(tank) == 0
        end
    end

    @testset "포트별 유량과 압력 미분" begin
        for count in 1:6
            areas = 1e-4 .* collect(1:count)
            heights = 0.05 .* collect(1:count)
            component = TankIL(; inlet_heights_m=heights, inlet_areas_m2=areas,
                initial_level_m=1.0, pressure_spec=:variable, tank_pressure_Pa=250000)
            @test NuriNetwork.component_internals(component) == count
            @test NuriNetwork.component_inputs(component) == 1
            @test NuriNetwork.component_outputs(component) == 2
            pressure = 250000.0
            density = NuriNetwork.liquid_density(component.fluid, pressure)
            x = initial_states(component)
            @test x[1] ≈ density
            view = LocalView(collect(1:count), (count+1):(2*count), 1:1, 1:1, 1:2, 1:0)
            for sign in (-1, 0, 1)
                flows = [0.05 * i * (-1)^i * sign for i in 1:count]
                pressures = [pressure + density * 9.81 * (1 - heights[i]) -
                    min(flows[i], 0.0)^2 / (2 * density * areas[i]^2) for i in 1:count]
                point = NetworkPoint([pressures; flows], copy(x), [pressure], 0.0)
                residual = zeros(2 * count)
                jacobian = zeros(2 * count, 2 * count)
                evaluate!(residual, jacobian, component, view, point, nothing)
                @test residual[1:count] == flows
                @test maximum(abs, residual[count+1:end]) < 1e-9
                for i in 1:count
                    @test jacobian[count+i, count+i] ≈ min(flows[i], 0.0) / (density * areas[i]^2)
                    @test jacobian[count+i, i] == 1
                    @test jacobian[i, count+i] == 1
                end
                rates = zeros(1)
                state_derivatives!(rates, component, view, point, nothing)
                @test rates[1] ≈ sum(flows) atol=1e-16
                outputs = zeros(2)
                component_outputs!(outputs, component, view, point, nothing)
                @test outputs ≈ [1, 1]
                point.u[1] = NaN
                @test_throws DomainError component_outputs!(outputs, component, view, point, nothing)
                point.u[1] = pressure
                point.z[1] = -10
                @test_throws DomainError component_outputs!(outputs, component, view, point, nothing)
                point.z[1] = pressure
                point.x[1] = 0.001
                @test_throws DomainError component_outputs!(outputs, component, view, point, nothing)
                point.x[1] = 0.0
                @test_throws DomainError component_outputs!(outputs, component, view, point, nothing)
            end
        end
        full = TankIL(; maximum_volume_m3=5.0, capacity_check=:error)
        check = LocalView([1], 2:2, 1:1, 1:0, 1:2, 1:0)
        over = NetworkPoint([101325.0, 0.0], 1.01 .* initial_states(full), Float64[], 0.0)
        @test_throws DomainError component_outputs!(zeros(2), full, check, over, nothing)
    end

    @testset "잠기지 않은 입구의 유출" begin
        tank = TankIL(; initial_level_m=0.12, inlet_heights_m=[0.2, 0.05],
            inlet_areas_m2=[0.001, 0.001], level_check=:none)
        view = LocalView([1, 2], 3:4, 1:1, 1:0, 1:2, 1:0)
        point = NetworkPoint([101325.0, 101325.0, -0.3, -0.11], initial_states(tank), Float64[], 0.0)
        dx = zeros(1)
        state_derivatives!(dx, tank, view, point, nothing)
        @test dx[1] == -0.11
        point.z[3] = 0.3
        state_derivatives!(dx, tank, view, point, nothing)
        @test dx[1] ≈ 0.19

        thermal = TankTL(; initial_level_m=0.1, inlet_heights_m=[0.2], level_check=:none)
        wall_view = LocalView([1, 2, 3], 4:7, 1:2, 1:0, 1:3, 1:0)
        point = NetworkPoint([101325.0, 300.0, 300.0, -0.1, -200.0, 300.0, 0.0],
            initial_states(thermal), Float64[], 0.0)
        rates = zeros(2)
        state_derivatives!(rates, thermal, wall_view, point, nothing)
        @test rates == [0.0, 0.0]
        point.z[7] = 4
        state_derivatives!(rates, thermal, wall_view, point, nothing)
        @test rates[2] * (point.x[1] + thermal.dead_mass_kg) ≈ 4
    end

    @testset "열액체의 상태 역산과 보존" begin
        fluid = NuriNetwork.DEFAULT_THERMAL_LIQUID
        @test_throws ArgumentError TankTL(; initial_temperature_K=600)
        @test_throws ArgumentError TankTL(; pressure_spec=:specified, tank_pressure_Pa=1e10)
        for pressure in (fluid.minimum_pressure_Pa, 101325.0, 6e5, fluid.maximum_pressure_Pa)
            for temperature in (fluid.minimum_temperature_K, 288.0, 313.16, 341.5, fluid.maximum_temperature_K)
                density = NuriNetwork.tl_density(fluid, temperature, pressure).value
                energy = NuriNetwork.tl_internal_energy(fluid, temperature, pressure).value
                enthalpy = energy + pressure / density
                restored = NuriNetwork.tank_temperature(fluid, pressure, enthalpy, 310.0)
                @test restored[1] ≈ temperature atol=1e-11
                @test restored[2] ≈ density rtol=1e-12
                @test restored[3] ≈ energy atol=1e-8
            end
        end
        for invalid in (NaN, -Inf, 1e12, -1.0e12)
            @test_throws DomainError NuriNetwork.tank_temperature(fluid, 101325.0, invalid, 310.0)
        end
        for count in 1:6
            heights = 0.02 .* collect(1:count)
            tank = TankTL(; tank_area_m2=0.003, initial_level_m=0.5, initial_temperature_K=310.0,
                inlet_heights_m=heights, inlet_areas_m2=fill(0.0001, count))
            x = initial_states(tank)
            @test tank.dead_mass_kg ≈ x[1] / 500
            @test NuriNetwork.component_internals(tank) == 3 * count + 1
            @test NuriNetwork.component_outputs(tank) == 3
            nodes = 2 * count + 1
            entries = nodes + 3 * count + 1
            view = LocalView(collect(1:nodes), (nodes+1):entries, 1:2, 1:0, 1:3, 1:0)
            for heat in (-400.0, 0.0, 400.0)
                z = fill(101325.0, entries)
                z[end] = heat
                total = 0.0
                for i in 1:count
                    flow = 0.01 * i * (-1)^i
                    z[nodes+3*i-2] = flow
                    z[nodes+3*i-1] = flow * (x[2] + 9.81 * (0.5 - heights[i]) + 80)
                    total += flow
                end
                point = NetworkPoint(z, copy(x), Float64[], 0.0)
                rates = zeros(2)
                state_derivatives!(rates, tank, view, point, nothing)
                @test rates[1] ≈ total
                @test rates[2] * (x[1] + tank.dead_mass_kg) ≈ heat + 80 * total atol=1e-9
                outputs = zeros(3)
                component_outputs!(outputs, tank, view, point, nothing)
                @test outputs ≈ [0.0015, 0.5, 310.0]
                point.z[1] = Inf
                @test_throws DomainError component_outputs!(outputs, tank, view, point, nothing)
            end
        end
    end
end
