# 명령행 인자를 케이스 로딩과 등록된 솔버에 연결한다.
# 버전, 솔버 목록, 실행 결과를 기존 형식으로 출력한다.

using NuriCore
using NuriFlow3D
using NuriGrid3D
using NuriHeat
using NuriHeat3D
using NuriMultibody
using NuriNetwork
using NuriSolid3D
using NuriSystem

function main(args)
    if args == ["version"]
        println("Nuri ", Base.pkgversion(NuriCore))
    elseif args == ["solvers"]
        for name in available_solvers()
            println(name)
        end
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
