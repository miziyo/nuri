# 대수 루프의 해석해, 복사 열수지 제조해, RK4 관측 차수를 검증한다.

using NuriCore
using NuriSystem

function build_linear_loop_system()
    system = BlockSystem()
    add_block!(system, "c", Constant(3.0))
    add_block!(system, "error", Sum([1, -1]))
    add_block!(system, "gain", Gain(4.0))
    connect!(system, ("c", 1), ("error", 1))
    connect!(system, ("error", 1), ("gain", 1))
    connect!(system, ("gain", 1), ("error", 2))
    return system
end

function build_quadratic_loop_system()
    system = BlockSystem()
    add_block!(system, "c", Constant(6.0))
    add_block!(system, "x", Sum([1, -1]))
    add_block!(system, "square", Product(2))
    connect!(system, ("c", 1), ("x", 1))
    connect!(system, ("x", 1), ("square", 1))
    connect!(system, ("x", 1), ("square", 2))
    connect!(system, ("square", 1), ("x", 2))
    return system
end

function build_thermal_control_loop_system()
    area_m2 = 1.0
    emissivity = 0.8
    space_temperature_K = 3.0
    exact_plate_temperature_K = 400.0
    control_gain_W_K = 10.0
    # 출처는 CODATA 2018의 Stefan-Boltzmann 상수 [W/(m² K⁴)]다.
    stefan_boltzmann_W_m2_K4 = 5.670374419e-8
    # 평형에서 제어기의 공급 열유량과 판의 복사 열유량을 같게 두고 설정 온도를 구한다.
    radiated_power_W = emissivity * stefan_boltzmann_W_m2_K4 * area_m2 *
        (exact_plate_temperature_K^4 - space_temperature_K^4)
    set_temperature_K = exact_plate_temperature_K + radiated_power_W / control_gain_W_K

    network = ThermalNetwork()
    add_component!(network, "heater", ControlledHeatSource(), "plate")
    add_component!(network, "radiation", ThermalRadiation(area_m2, emissivity), "plate", "space")
    add_component!(network, "space", FixedTemperature(space_temperature_K), "space")
    add_temperature_output!(network, "plate")

    system = BlockSystem()
    add_block!(system, "setpoint", Constant(set_temperature_K))
    add_block!(system, "error", Sum([1, -1]))
    add_block!(system, "gain", Gain(control_gain_W_K))
    add_block!(system, "plate", ThermalNetworkBlock(network))
    connect!(system, ("setpoint", 1), ("error", 1))
    connect!(system, ("plate", 1), ("error", 2))
    connect!(system, ("error", 1), ("gain", 1))
    connect!(system, ("gain", 1), ("plate", 1))
    return system
end

function build_integrated_cubic_loop_system()
    system = BlockSystem()
    add_block!(system, "x", Integrator(2.0))
    add_block!(system, "y", Sum([1, -1]))
    add_block!(system, "cube", Product(3))
    add_block!(system, "negative", Gain(-1.0))
    connect!(system, ("x", 1), ("y", 1))
    for port in 1:3
        connect!(system, ("y", 1), ("cube", port))
    end
    connect!(system, ("cube", 1), ("y", 2))
    connect!(system, ("y", 1), ("negative", 1))
    connect!(system, ("negative", 1), ("x", 1))
    return system
end

@testset "대수 루프 해석해와 제조해" begin
    # y = 4(3 - y)의 해 y = 2.4와 e = 3/(1 + 4)를 쓴다. 절대 오차 한계는 1e-12다.
    result = simulate(build_linear_loop_system(), RK4(); t_end=1.0, n_steps=1)
    exact_gain = 2.4
    exact_error_signal = 0.6
    numerical_gain = signal(result, "gain")[end]
    numerical_error_signal = signal(result, "error")[end]
    gain_error = abs(numerical_gain - exact_gain)
    error_signal_error = abs(numerical_error_signal - exact_error_signal)
    println("Algebraic loop linear gain reference: ", exact_gain,
        " numerical: ", numerical_gain, " error: ", gain_error)
    println("Algebraic loop linear sum reference: ", exact_error_signal,
        " numerical: ", numerical_error_signal, " error: ", error_signal_error)
    @test gain_error < 1e-12
    @test error_signal_error < 1e-12

    # x² + x - 6 = 0의 양의 근은 2다. 절대 오차 한계는 1e-12다.
    result = simulate(build_quadratic_loop_system(), RK4(); t_end=1.0, n_steps=1)
    exact_x = 2.0
    numerical_x = signal(result, "x")[end]
    x_error = abs(numerical_x - exact_x)
    println("Algebraic loop quadratic reference: ", exact_x,
        " numerical: ", numerical_x, " error: ", x_error)
    @test x_error < 1e-12

    # 제어 설정값을 열수지에서 역산한 제조해는 400 K다. 절대 오차 한계는 1e-9 K다.
    result = simulate(build_thermal_control_loop_system(), RK4(); t_end=1.0, n_steps=1)
    exact_temperature_K = 400.0
    numerical_temperature_K = signal(result, "plate")[end]
    temperature_error_K = abs(numerical_temperature_K - exact_temperature_K)
    println("Algebraic loop thermal plate reference [K]: ", exact_temperature_K,
        " numerical [K]: ", numerical_temperature_K, " error [K]: ", temperature_error_K)
    @test temperature_error_K < 1e-9

    # (1 + 3y²) dy/dt = -y를 분리하면 t = ln(y₀/y) + (3/2)(y₀² - y²)다.
    # y₀ = 1에서 y = 0.5에 도달하는 시각을 쓰고 x = y + y³으로 기준 상태를 구한다.
    # 각 관측 차수는 [3.9, 4.15], 40단계의 절대 오차는 1e-8 미만이어야 한다.
    final_time_s = log(2) + 1.125
    exact_x = 0.625
    exact_y = 0.5
    steps = [5, 10, 20, 40]
    x_values = Float64[]
    y_values = Float64[]
    x_errors = Float64[]
    y_errors = Float64[]
    system = build_integrated_cubic_loop_system()
    for n in steps
        result = simulate(system, RK4(); t_end=final_time_s, n_steps=n)
        numerical_x = signal(result, "x")[end]
        numerical_y = signal(result, "y")[end]
        push!(x_values, numerical_x)
        push!(y_values, numerical_y)
        push!(x_errors, abs(numerical_x - exact_x))
        push!(y_errors, abs(numerical_y - exact_y))
    end
    time_steps_s = final_time_s ./ steps
    x_orders = observed_order(time_steps_s, x_errors)
    y_orders = observed_order(time_steps_s, y_errors)
    println("Algebraic loop integrated cubic time [s]: ", final_time_s, " steps: ", steps)
    println("Algebraic loop integrated cubic x reference: ", exact_x,
        " numerical: ", x_values, " errors: ", x_errors, " orders: ", x_orders)
    println("Algebraic loop integrated cubic y reference: ", exact_y,
        " numerical: ", y_values, " errors: ", y_errors, " orders: ", y_orders)
    @test all(3.9 .<= x_orders .<= 4.15)
    @test all(3.9 .<= y_orders .<= 4.15)
    @test x_errors[end] < 1e-8
    @test y_errors[end] < 1e-8
end
