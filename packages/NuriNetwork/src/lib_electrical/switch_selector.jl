# 작업 311l: Semiconductor Switch Selector의 Switch 블록.
#
# 식 출처는 MathWorks 문서 (semiconductorswitchselector)다. 이 블록은 스위칭 소자와 라이브러리 블록을 고르면 그 블록을
# 그대로 쓴다 (충실도 선택). 그래서 Nuri에서는 고른 기존 부품을 돌려주는 생성 함수로 둔다.

const EE_SWITCH_SELECTOR_BLOCKS = Dict(
    :mosfet => (:ideal_semiconductor_switch, :mosfet_ideal_switching, :n_channel_mosfet, :p_channel_mosfet),
    :igbt => (:ideal_semiconductor_switch, :igbt_ideal_switching),
    :thyristor => (:thyristor_piecewise_linear,),
    :gto => (:gto,))

"""
    SemiconductorSwitchSelector(; switching_device=:mosfet, library_block=:ideal_semiconductor_switch, kwargs...)

Semiconductor Switch Selector의 Switch 블록이다. 고른 라이브러리 블록을 그 키워드 (`kwargs`)로 만들어 돌려준다.

| switching_device | library_block | 돌려주는 부품 | 포트 |
|---|---|---|---|
| `:mosfet` | `:ideal_semiconductor_switch` | [`IdealSemiconductorSwitch`](@ref) | (+, −), 게이트 입력 |
| `:mosfet` | `:mosfet_ideal_switching` | [`IdealMOSFET`](@ref) | (D, S), 게이트 입력 |
| `:mosfet` | `:n_channel_mosfet`, `:p_channel_mosfet` | `NChannelMOSFET`, `PChannelMOSFET` | (G, D, S) 전기 게이트 |
| `:igbt` | `:ideal_semiconductor_switch`, `:igbt_ideal_switching` | `IdealSemiconductorSwitch`, `IdealIGBT` | (C, E), 게이트 입력 |
| `:thyristor` | `:thyristor_piecewise_linear` | `PiecewiseLinearThyristor` | (A, K), 게이트 입력 |
| `:gto` | `:gto` | `GTO` | (A, K), 게이트 입력 |

없는 선택지: N-Channel IGBT, Thyristor (높은 충실도), 열 포트, 4단자 MOSFET. N-Channel·P-Channel MOSFET은 전기 게이트
포트로만 쓴다 (PS 게이트 연결은 Controlled Voltage Source를 G와 S 사이에 둔다).
"""
function SemiconductorSwitchSelector(; switching_device=:mosfet, library_block=:ideal_semiconductor_switch, kwargs...)
    if !haskey(EE_SWITCH_SELECTOR_BLOCKS, switching_device)
        throw(ArgumentError("switching_device must be :mosfet, :igbt, :thyristor or :gto"))
    end
    if library_block ∉ EE_SWITCH_SELECTOR_BLOCKS[switching_device]
        throw(ArgumentError("library_block $(library_block) is not available for $(switching_device)"))
    end
    if library_block === :ideal_semiconductor_switch
        return IdealSemiconductorSwitch(; kwargs...)
    elseif library_block === :mosfet_ideal_switching
        return IdealMOSFET(; kwargs...)
    elseif library_block === :n_channel_mosfet
        return NChannelMOSFET(; kwargs...)
    elseif library_block === :p_channel_mosfet
        return PChannelMOSFET(; kwargs...)
    elseif library_block === :igbt_ideal_switching
        return IdealIGBT(; kwargs...)
    elseif library_block === :thyristor_piecewise_linear
        return PiecewiseLinearThyristor(; kwargs...)
    end
    return GTO(; kwargs...)
end
