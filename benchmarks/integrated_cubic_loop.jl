# 009와 010에서 같은 적분형 대수 루프 회로를 사용한다.

using NuriSystem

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
