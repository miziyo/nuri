# 311o. 외부 자료 없이 단일 입자 전지의 케이스 파일, 포트와 개방 전위 표를 검사한다.
module SingleParticleExampleTests

using Test
using TOML
using NuriNetwork

include("SimscapeExamples.jl")
const Examples = SimscapeExamples

choice(value) = "option.$value = $value (option) [1]"

# 아래 수치와 두 직선 전위 표는 단위와 보간을 검사하기 위한 합성 입력이다.
function test_cell(folder)
    tag = basename(folder)
    open(joinpath(folder, tag * ".netlist.txt"), "w") do io
        println(io, "## 블록")
        println(io, "### cell")
        println(io, "library: batt_lib/Cells/Electrochemical/Battery Single Particle")
        println(io, "  L1: n1")
        println(io, "  R1: n2")
        println(io, "  R2: n3")
    end
    netlist = Examples.read_netlist(folder)
    block = netlist.blocks["cell"]
    data = block.parameters
    data["ExtrapolationMethod"] = choice("nearest")
    data["PlatingMethod"] = choice("none")
    data["InnerSEIMethod"] = choice("none")
    data["ThicknessAnode"] = "45 [um]"
    data["ThicknessSeparator"] = "20 [um]"
    data["ThicknessCathode"] = "64 [um]"
    data["ElectrolyteLayerCountAnode"] = "3 [1]"
    data["ElectrolyteLayerCountSeparator"] = "2 [1]"
    data["ElectrolyteLayerCountCathode"] = "4 [1]"
    data["ShellCountAnode"] = "5 [1]"
    data["ShellCountCathode"] = "6 [1]"
    data["ElectrodePlateArea"] = "110 [cm^2]"
    data["ParticleRadiusAnode"] = "4 [um]"
    data["ParticleRadiusCathode"] = "0.3 [um]"
    data["ActiveMaterialVolumeFractionAnode"] = "0.51 [1]"
    data["ActiveMaterialVolumeFractionCathode"] = "0.42 [1]"
    data["MaximumConcentrationAnode"] = "28 [kmol/m^3]"
    data["MaximumConcentrationCathode"] = "19 [kmol/m^3]"
    data["MinimumStoichiometryAnode"] = "0.1 [1]"
    data["MaximumStoichiometryAnode"] = "0.9 [1]"
    data["MinimumStoichiometryCathode"] = "0.2 [1]"
    data["MaximumStoichiometryCathode"] = "0.8 [1]"
    data["ActiveMaterialDiffusionCoefficientAnode"] = "2e-14 [m^2/s]"
    data["ActiveMaterialDiffusionCoefficientCathode"] = "1e-18 [m^2/s]"
    data["ConductivityAnode"] = "42 [S/m]"
    data["ConductivityCathode"] = "1.2 [S/m]"
    data["CurrentCollectorResistance"] = "15 [mOhm]"
    data["ElectrolyteVolumeFractionAnode"] = "0.35 [1]"
    data["ElectrolyteVolumeFractionSeparator"] = "0.6 [1]"
    data["ElectrolyteVolumeFractionCathode"] = "0.43 [1]"
    data["BruggemanExponentAnode"] = "1.4 [1]"
    data["BruggemanExponentSeparator"] = "1.4 [1]"
    data["BruggemanExponentCathode"] = "1.4 [1]"
    data["ElectrolyteConductivity"] = "0.93 [S/m]"
    data["TransferenceNumber"] = "0.4 [1]"
    data["ElectrolyteDiffusionCoefficient"] = "2.5e-10 [m^2/s]"
    data["ChargeTransferRateAnode"] = "8e-13 [m^(5/2)/(mol^(1/2)*s)]"
    data["ChargeTransferRateCathode"] = "4e-13 [m^(5/2)/(mol^(1/2)*s)]"
    data["BatteryThermalMass"] = "50 [J/K]"
    data["ArrheniusReferenceTemperature"] = "30 [degC]"
    data["ActiveMaterialDiffusionActivationEnergyAnode"] = "22 [kJ/mol]"
    data["ActiveMaterialDiffusionActivationEnergyCathode"] = "24 [kJ/mol]"
    data["ElectrolyteDiffusionActivationEnergy"] = "19 [kJ/mol]"
    data["ConductivityActivationEnergyAnode"] = "3.2 [kJ/mol]"
    data["ConductivityActivationEnergyCathode"] = "3.3 [kJ/mol]"
    data["ElectrolyteConductivityActivationEnergy"] = "10 [kJ/mol]"
    data["ChargeTransferActivationEnergyAnode"] = "14 [kJ/mol]"
    data["ChargeTransferActivationEnergyCathode"] = "16 [kJ/mol]"
    data["averageElectrolyteConcentration"] = "1.1 [kmol/m^3] (specify on, High)"
    data["stateOfCharge"] = "0.25 [1] (specify on, High)"
    data["batteryCurrent"] = "0 [A] (specify off, None)"
    data["batteryTemperature"] = "21 [degC] (specify on, High)"
    data["StoichiometryBreakpointsSpecification"] = choice("normalized")
    data["NormalizedStoichiometryBreakpoints"] = "[0 0.5 1] [1]"
    data["OpenCircuitPotentialAnode"] = "[300; 200; 100] [mV]"
    data["OpenCircuitPotentialCathode"] = "[4.2 3.8 3.4] [V]"
    return netlist, block
end

function roundtrip(netlist, block)
    builder = Examples.CaseBuilder(netlist)
    placed = only(Examples.place_component(builder, block, Set{String}()))
    @test placed.nodes == ["n1", "n2", "n3"]
    parameters = copy(placed.params)
    parameters["name"] = "cell"
    parameters["nodes"] = placed.nodes
    io = IOBuffer()
    TOML.print(io, parameters)
    return NuriNetwork.network_component_from_params(TOML.parse(String(take!(io))))
end

@testset "311o 단일 입자 전지 예제" begin
    mktempdir() do folder
        netlist, block = test_cell(folder)
        cell = roundtrip(netlist, block)
        @test cell isa BatterySingleParticle
        @test cell.p.L_a ≈ 45e-6
        @test cell.p.A ≈ 0.011
        @test cell.p.eps_a ≈ 0.51
        @test cell.p.eps_c ≈ 0.42
        @test cell.p.D_a ≈ 2e-14
        @test cell.p.D_c ≈ 1e-18
        @test cell.p.R_cc ≈ 0.015
        @test cell.p.T_ref ≈ 303.15
        @test (cell.p.N_a, cell.p.N_c, cell.p.n_a, cell.p.n_s, cell.p.n_c) == (5, 6, 3, 2, 4)
        state = NuriNetwork.initial_states(cell)
        @test length(state) == 21
        @test state[end] ≈ 294.15
        @test state[1:5] ≈ fill(28000 * 0.3, 5)
        @test state[6:11] ≈ fill(19000 * 0.65, 6)
        @test state[12:20] ≈ fill(1100.0, 9)
        # z_a = 0.25, z_c = 0.75일 때 U_a = 0.25 V, U_c = 3.6 V다.
        @test NuriNetwork.bsp_ocv(cell, :anode, state[1]) ≈ 0.25
        @test NuriNetwork.bsp_ocv(cell, :cathode, state[6]) ≈ 3.6

        data = block.parameters
        data["StoichiometryBreakpointsSpecification"] = choice("absolute")
        data["AbsoluteStoichiometryBreakpointsAnode"] = "[0.1 0.5] [1]"
        data["AbsoluteStoichiometryBreakpointsCathode"] = "[0.2; 0.5; 0.8] [1]"
        data["OpenCircuitPotentialAbsoluteAnode"] = "[0.4 0.2] [V]"
        data["OpenCircuitPotentialAbsoluteCathode"] = "[4200 4000 3800] [mV]"
        data["averageElectrolyteConcentration"] = "900 [mol/m^3] (specify off, High)"
        cell = roundtrip(netlist, block)
        @test cell.p.absolute_axis
        @test NuriNetwork.bsp_ocv(cell, :anode, state[1]) ≈ 0.3
        @test NuriNetwork.bsp_ocv(cell, :cathode, state[6]) ≈ 3.9
        @test NuriNetwork.bsp_ocv(cell, :anode, 0.0) ≈ 0.4
        @test NuriNetwork.bsp_ocv(cell, :anode, 28000.0) ≈ 0.2
        @test NuriNetwork.initial_states(cell)[12:20] ≈ fill(1200.0, 9)

        for (key, bad) in ("PlatingMethod" => choice("enabled"), "InnerSEIMethod" => choice("growth"),
                "ExtrapolationMethod" => choice("linear"), "BruggemanExponentCathode" => "1.6 [1]",
                "StoichiometryBreakpointsSpecification" => choice("unknown"), "ShellCountAnode" => "2.5 [1]",
                "ElectrolyteLayerCountSeparator" => "1 [1]", "ElectrodePlateArea" => "[1 2] [m^2]",
                "OpenCircuitPotentialAbsoluteAnode" => "[0.3 0.2; 0.2 0.1] [V]",
                "averageElectrolyteConcentration" => "1230 [mol/m^3] (specify on, Low)",
                "batteryCurrent" => "1 [A] (specify on, High)",
                "batteryTemperature" => "300 [K] (specify on, Low)",
                "stateOfCharge" => "0.3 [1] (specify off, High)")
            saved = data[key]
            data[key] = bad
            @test_throws Examples.UnsupportedBlock Examples.single_particle_parameters(netlist, block)
            data[key] = saved
        end
        saved_area = data["ElectrodePlateArea"]
        data["ElectrodePlateArea"] = "1 [unknownArea]"
        failure = try
            Examples.single_particle_parameters(netlist, block)
            nothing
        catch problem
            problem
        end
        @test failure isa Examples.UnsupportedBlock
        if failure isa Examples.UnsupportedBlock
            @test failure.path == block.path
            @test occursin("ElectrodePlateArea", failure.reason)
        end
        data["ElectrodePlateArea"] = saved_area
        data["OpenCircuitPotentialAbsoluteAnode"] = "[0.4 0.3 0.2] [V]"
        @test_throws Examples.UnsupportedBlock roundtrip(netlist, block)
        delete!(data, "OpenCircuitPotentialAbsoluteAnode")
        @test_throws Examples.UnsupportedBlock Examples.single_particle_parameters(netlist, block)
    end
end

include("test_battery_equivalent.jl")

end
