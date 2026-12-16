# 부품 식의 야코비안을 계산하는 작은 전진 자동 미분 수를 정의한다.
#
# 이중수 x = a + Σ bⱼ εⱼ (εⱼ² = 0, εⱼ εₖ = 0)에 식 f를 적용하면 f(x) = f(a) + Σ f'(a) bⱼ εⱼ다.
# 부품의 국소 미지수 zⱼ를 zⱼ + εⱼ로 두고 잔차를 계산하면 εⱼ의 계수가 ∂F/∂zⱼ다.
# 차분과 달리 반올림 오차 외의 오차가 없다.

"""
    LocalDual(value, partials::NTuple{N, Float64})

값 a와 N개 국소 미지수에 대한 편미분 (b₁, …, b_N)을 가진 이중수다.
사칙연산, 거듭제곱, √, exp, log를 연쇄 법칙으로 계산한다. 비교는 값 a만 쓴다.
"""
struct LocalDual{N} <: Real
    value::Float64
    partials::NTuple{N, Float64}
end

"""
    dual_value(x)

이중수의 값 a를 반환한다. 실수는 그대로 반환한다.
"""
dual_value(x::LocalDual) = x.value
dual_value(x::Real) = Float64(x)

"""
    seed_duals(values::NTuple{N, Float64}) -> NTuple{N, LocalDual{N}}

k번째 값에 εₖ를 붙인 이중수 묶음 (zₖ + εₖ)을 만든다.
"""
@inline function seed_duals(values::NTuple{N, Float64}) where {N}
    return ntuple(Val(N)) do k
        partials = ntuple(j -> j == k ? 1.0 : 0.0, Val(N))
        LocalDual{N}(values[k], partials)
    end
end

# 편미분 묶음의 선형 결합 α b + β c.
@inline function combine_partials(alpha, b::NTuple{N, Float64}, beta, c::NTuple{N, Float64}) where {N}
    return ntuple(j -> alpha * b[j] + beta * c[j], Val(N))
end

@inline function scale_partials(alpha, b::NTuple{N, Float64}) where {N}
    return ntuple(j -> alpha * b[j], Val(N))
end

# 실수와 섞이는 연산은 실수를 상수 (편미분 0)로 본다.
Base.promote_rule(::Type{LocalDual{N}}, ::Type{<:Real}) where {N} = LocalDual{N}
Base.convert(::Type{LocalDual{N}}, x::LocalDual{N}) where {N} = x
Base.convert(::Type{LocalDual{N}}, x::Real) where {N} = LocalDual{N}(Float64(x), ntuple(_ -> 0.0, Val(N)))
LocalDual{N}(x::Real) where {N} = convert(LocalDual{N}, x)
Base.float(x::LocalDual) = x

# (a + b ε) ± (c + d ε) = (a ± c) + (b ± d) ε.
Base.:+(x::LocalDual{N}, y::LocalDual{N}) where {N} = LocalDual{N}(x.value + y.value, combine_partials(1.0, x.partials, 1.0, y.partials))
Base.:-(x::LocalDual{N}, y::LocalDual{N}) where {N} = LocalDual{N}(x.value - y.value, combine_partials(1.0, x.partials, -1.0, y.partials))
Base.:-(x::LocalDual{N}) where {N} = LocalDual{N}(-x.value, scale_partials(-1.0, x.partials))

# (a + b ε)(c + d ε) = a c + (a d + b c) ε.
function Base.:*(x::LocalDual{N}, y::LocalDual{N}) where {N}
    return LocalDual{N}(x.value * y.value, combine_partials(y.value, x.partials, x.value, y.partials))
end

# (a + b ε)/(c + d ε) = a/c + (b c − a d)/c² ε.
function Base.:/(x::LocalDual{N}, y::LocalDual{N}) where {N}
    quotient = x.value / y.value
    return LocalDual{N}(quotient, combine_partials(1 / y.value, x.partials, -quotient / y.value, y.partials))
end

# 실수와의 연산은 승격 없이 바로 계산한다 (편미분 묶음을 새로 만들지 않는다).
Base.:+(x::LocalDual{N}, y::Real) where {N} = LocalDual{N}(x.value + y, x.partials)
Base.:+(x::Real, y::LocalDual{N}) where {N} = LocalDual{N}(x + y.value, y.partials)
Base.:-(x::LocalDual{N}, y::Real) where {N} = LocalDual{N}(x.value - y, x.partials)
Base.:-(x::Real, y::LocalDual{N}) where {N} = LocalDual{N}(x - y.value, scale_partials(-1.0, y.partials))
Base.:*(x::LocalDual{N}, y::Real) where {N} = LocalDual{N}(x.value * y, scale_partials(y, x.partials))
Base.:*(x::Real, y::LocalDual{N}) where {N} = LocalDual{N}(x * y.value, scale_partials(x, y.partials))
Base.:/(x::LocalDual{N}, y::Real) where {N} = LocalDual{N}(x.value / y, scale_partials(1 / y, x.partials))
function Base.:/(x::Real, y::LocalDual{N}) where {N}
    quotient = x / y.value
    return LocalDual{N}(quotient, scale_partials(-quotient / y.value, y.partials))
end

# f(a + b ε) = f(a) + f'(a) b ε.
@inline chain(x::LocalDual{N}, value, slope) where {N} = LocalDual{N}(value, scale_partials(slope, x.partials))

Base.:^(x::LocalDual, n::Integer) = chain(x, x.value^n, n == 0 ? 0.0 : n * x.value^(n - 1))
Base.:^(x::LocalDual, n::Real) = chain(x, x.value^n, n * x.value^(n - 1))

function Base.sqrt(x::LocalDual)
    root = sqrt(x.value)
    return chain(x, root, 1 / (2 * root))
end

function Base.exp(x::LocalDual)
    value = exp(x.value)
    return chain(x, value, value)
end

Base.log(x::LocalDual) = chain(x, log(x.value), 1 / x.value)

function Base.tanh(x::LocalDual)
    value = tanh(x.value)
    return chain(x, value, 1 - value^2)
end
Base.abs(x::LocalDual) = x.value < 0 ? -x : x

# 비교는 값만 본다 (갈래를 고를 때 쓴다).
Base.:<(x::LocalDual, y::LocalDual) = x.value < y.value
Base.:<(x::LocalDual, y::Real) = x.value < y
Base.:<(x::Real, y::LocalDual) = x < y.value
Base.:<=(x::LocalDual, y::LocalDual) = x.value <= y.value
Base.:<=(x::LocalDual, y::Real) = x.value <= y
Base.:<=(x::Real, y::LocalDual) = x <= y.value
Base.:(==)(x::LocalDual, y::LocalDual) = x.value == y.value
Base.:(==)(x::LocalDual, y::Real) = x.value == y
Base.:(==)(x::Real, y::LocalDual) = x == y.value
Base.isfinite(x::LocalDual) = isfinite(x.value) && all(isfinite, x.partials)

"""
    stamp_dual_rows!(residual, jacobian, rows, columns, equations)

이중수로 계산한 식 equations[k]의 값을 잔차 행 rows[k]에 더하고, 편미분 εⱼ의 계수를
야코비안 (rows[k], columns[j])에 더한다. 열 번호 0 (기준 절점)은 건너뛴다.
"""
@inline function stamp_dual_rows!(residual, jacobian, rows, columns, equations)
    for k in eachindex(equations)
        row = rows[k]
        equation = equations[k]
        residual[row] += equation.value
        for j in eachindex(columns)
            add_jacobian!(jacobian, row, columns[j], equation.partials[j])
        end
    end
    return nothing
end
