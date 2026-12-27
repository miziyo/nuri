# Nuri와 외부 도구가 같은 계수와 열원을 사용하도록 행 기준 희소행렬로 내보낸다.
module MatrixExport

using SparseArrays
export write_system

"""
    write_system(folder, stiffness, rhs)

선형계 K T = F의 K [W/K]를 0부터 시작하는 행 압축 형식으로, F [W]를 배정밀도로 쓴다.
"""
function write_system(folder, stiffness, rhs)
    if Base.ENDIAN_BOM != 0x04030201
        throw(ArgumentError("외부 비교용 파일은 작은 바이트가 먼저 오는 컴퓨터에서 지원합니다."))
    end
    if size(stiffness) != (length(rhs), length(rhs))
        throw(ArgumentError("계수 행렬과 하중 벡터의 크기가 맞지 않습니다."))
    end
    if length(rhs) > typemax(Int32) || nnz(stiffness) > typemax(Int32)
        throw(ArgumentError("외부 시험용 행렬 크기를 넘었습니다."))
    end
    by_row = copy(transpose(stiffness))
    write(joinpath(folder, "row.bin"), Int32.(by_row.colptr .- 1))
    write(joinpath(folder, "column.bin"), Int32.(by_row.rowval .- 1))
    write(joinpath(folder, "values.bin"), by_row.nzval)
    write(joinpath(folder, "rhs.bin"), rhs)
    return nothing
end

end
