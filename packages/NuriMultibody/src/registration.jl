# 시스템 케이스의 블록 종류 "multibody"와 케이스 솔버 "multibody"를 등록한다.

function __init__()
    NuriSystem.register_block_type!("multibody", multibody_block_from_params)
    NuriCore.register_solver!("multibody", run_multibody_case; summary=multibody_summary)
    return nothing
end
