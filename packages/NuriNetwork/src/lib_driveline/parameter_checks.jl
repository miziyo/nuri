# lib_driveline 부품이 함께 쓰는 매개변수 검사 함수다.

"""
    checked_positive_parameter(value, name)

유한한 양수인지 검사하고 Float64로 반환한다.
"""
function checked_positive_parameter(value, name)
    parameter = finite_mechanical_parameter(value, name)
    if parameter <= 0
        throw(ArgumentError("$name must be positive"))
    end
    return parameter
end

"""
    checked_nonnegative_parameter(value, name)

유한한 0 이상의 값인지 검사하고 Float64로 반환한다.
"""
function checked_nonnegative_parameter(value, name)
    parameter = finite_mechanical_parameter(value, name)
    if parameter < 0
        throw(ArgumentError("$name must be nonnegative"))
    end
    return parameter
end
