using NuriCore
using NuriHeat
using NuriSystem

function main(args)
    if args == ["version"]
        println("Nuri ", Base.pkgversion(NuriCore))
    elseif args == ["solvers"]
        foreach(println, available_solvers())
    elseif length(args) == 2 && args[1] == "run"
        case = load_case(args[2])
        println("Case: ", case.name, " (", case.solver, ")")
        result = run_case(case)
        print(result_summary(case, result))
        println()
    else
        println(stderr, "Usage: nuri.jl version | solvers | run <case.toml>")
        return 1
    end
    return 0
end

exit(try
    main(ARGS)
catch exception
    showerror(stderr, exception)
    println(stderr)
    1
end)
