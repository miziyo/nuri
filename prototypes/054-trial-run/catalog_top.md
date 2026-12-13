## MassSpringDamperWithControllerExample / MassSpringDamperWithController
folder: %USERPROFILE%\Documents\MATLAB\Examples\R2026a\simscape\MassSpringDamperWithControllerExample
solver VariableStepAuto, stop 10.0, reltol 1e-3, abstol 1e-3, maxstep 0.1
- 1 x BlockType:DiscretePulseGenerator
- 1 x BlockType:Sum
- 1 x fl_lib/Mechanical/Mechanical Sensors/Ideal Translational Motion Sensor
- 1 x fl_lib/Mechanical/Mechanical Sources/Ideal Force Source
- 1 x fl_lib/Mechanical/Translational Elements/Mass
- 2 x fl_lib/Mechanical/Translational Elements/Mechanical Translational Reference
- 1 x fl_lib/Mechanical/Translational Elements/Translational Damper
- 1 x fl_lib/Mechanical/Translational Elements/Translational Spring
- 1 x nesl_utility/PS-Simulink Converter
- 1 x nesl_utility/Simulink-PS Converter
- 1 x nesl_utility/Solver Configuration
- 1 x slpidlib/PID Controller

## MassSpringDamperWithControllerExample / sl_discontinuities
folder: %USERPROFILE%\Documents\MATLAB\Examples\R2026a\simscape\MassSpringDamperWithControllerExample
solver VariableStepAuto, stop 10.0, reltol 1e-3, abstol auto, maxstep auto
- 1 x BlockType:Backlash
- 2 x BlockType:Constant
- 3 x BlockType:DataTypeDuplicate
- 1 x BlockType:DeadZone
- 1 x BlockType:Delay
- 2 x BlockType:Gain
- 1 x BlockType:HitCross
- 2 x BlockType:Product
- 1 x BlockType:Quantizer
- 1 x BlockType:RateLimiter
- 4 x BlockType:RelationalOperator
- 1 x BlockType:Relay
- 1 x BlockType:SampleTimeMath
- 1 x BlockType:Saturate
- 1 x BlockType:Signum
- 4 x BlockType:Sum
- 5 x BlockType:Switch
- 2 x BlockType:VariablePulseGenerator
- 1 x BlockType:ZeroOrderHold
- 1 x sl_discontinuities/Saturation Dynamic
- 2 x sl_signal_attributes/Data Type Propagation

## MassSpringDamperWithControllerExample / sl_signal_attributes
folder: %USERPROFILE%\Documents\MATLAB\Examples\R2026a\simscape\MassSpringDamperWithControllerExample
solver VariableStepAuto, stop 10.0, reltol 1e-3, abstol auto, maxstep auto
- 1 x BlockType:BusToVector
- 3 x BlockType:DataTypeConversion
- 2 x BlockType:DataTypeDuplicate
- 1 x BlockType:Gain
- 1 x BlockType:InitialCondition
- 1 x BlockType:Probe
- 1 x BlockType:RateTransition
- 1 x BlockType:S-Function
- 1 x BlockType:SampleTimeMath
- 1 x BlockType:SignalConversion
- 1 x BlockType:SignalSpecification
- 1 x BlockType:UnitConversion
- 1 x BlockType:Width
- 1 x sl_signal_attributes/Data Type Propagation

## MassSpringDamperWithControllerExample / slpidlib
folder: %USERPROFILE%\Documents\MATLAB\Examples\R2026a\simscape\MassSpringDamperWithControllerExample
solver VariableStepAuto, stop 10.0, reltol 1e-3, abstol auto, maxstep auto
- 2 x BlockType:DiscreteIntegrator
- 10 x BlockType:Gain
- 36 x BlockType:Ground
- 2 x BlockType:Integrator
- 52 x BlockType:SignalSpecification
- 7 x BlockType:Sum
- 77 x BlockType:Terminator

## MechanicalSystemWithTranslationalHardStopExample / MechanicalSystemWithTranslationalHardStop
folder: %USERPROFILE%\Documents\MATLAB\Examples\R2026a\simscape\MechanicalSystemWithTranslationalHardStopExample
solver ode15s, stop 40, reltol 1e-3, abstol 1e-3, maxstep 1
- 1 x BlockType:Scope
- 2 x fl_lib/Mechanical/Mechanical Sensors/Ideal Translational Motion Sensor
- 1 x fl_lib/Mechanical/Mechanical Sources/Ideal Translational Velocity Source
- 2 x fl_lib/Mechanical/Translational Elements/Mass
- 5 x fl_lib/Mechanical/Translational Elements/Mechanical Translational Reference
- 2 x fl_lib/Mechanical/Translational Elements/Translational Damper
- 1 x fl_lib/Mechanical/Translational Elements/Translational Hard Stop
- 1 x fl_lib/Mechanical/Translational Elements/Translational Spring
- 2 x fl_lib/Physical Signals/Sinks/PS Terminator
- 1 x nesl_utility/PS-Simulink Converter
- 1 x nesl_utility/Simulink-PS Converter
- 1 x nesl_utility/Solver Configuration
- 1 x simulink/Sources/Repeating Sequence

## MechanicalRotationalSystemWithStickSlipMotionExample / MechanicalRotationalSystemWithStickSlipMotion
folder: %USERPROFILE%\Documents\MATLAB\Examples\R2026a\simscape\MechanicalRotationalSystemWithStickSlipMotionExample
solver VariableStepAuto, stop 10.0, reltol 1e-3, abstol 1e-3, maxstep 0.2
- 2 x BlockType:Scope
- 2 x fl_lib/Mechanical/Mechanical Sensors/Ideal Rotational Motion Sensor
- 1 x fl_lib/Mechanical/Mechanical Sources/Ideal Angular Velocity Source
- 1 x fl_lib/Mechanical/Rotational Elements/Inertia
- 4 x fl_lib/Mechanical/Rotational Elements/Mechanical Rotational Reference
- 1 x fl_lib/Mechanical/Rotational Elements/Rotational Damper
- 1 x fl_lib/Mechanical/Rotational Elements/Rotational Friction
- 1 x fl_lib/Mechanical/Rotational Elements/Rotational Spring
- 3 x fl_lib/Physical Signals/Sinks/PS Terminator
- 1 x nesl_utility/PS-Simulink Converter
- 1 x nesl_utility/Simulink-PS Converter
- 1 x nesl_utility/Solver Configuration
- 1 x simulink/Sources/Repeating Sequence

## RCCircuitInSimulinkAndSimscapeExample / RCCircuitInSimulinkAndSimscape
folder: %USERPROFILE%\Documents\MATLAB\Examples\R2026a\simscape\RCCircuitInSimulinkAndSimscapeExample
solver ode15s, stop .02, reltol 1e-3, abstol 1e-3, maxstep 1e-3
- 1 x BlockType:DiscretePulseGenerator
- 1 x BlockType:Mux
- 1 x BlockType:Scope
- 1 x BlockType:Sum
- 1 x BlockType:TransferFcn
- 1 x fl_lib/Electrical/Electrical Elements/Capacitor
- 2 x fl_lib/Electrical/Electrical Elements/Electrical Reference
- 1 x fl_lib/Electrical/Electrical Elements/Resistor
- 1 x fl_lib/Electrical/Electrical Sensors/Voltage Sensor
- 1 x fl_lib/Electrical/Electrical Sources/Controlled Voltage Source
- 1 x nesl_utility/PS-Simulink Converter
- 1 x nesl_utility/Simulink-PS Converter
- 1 x nesl_utility/Solver Configuration

## CascadedRCCircuitInSimulinkAndSimscapeExample / CascadedRCCircuitInSimulinkAndSimscape
folder: %USERPROFILE%\Documents\MATLAB\Examples\R2026a\simscape\CascadedRCCircuitInSimulinkAndSimscapeExample
solver ode15s, stop .02, reltol 1e-3, abstol 1e-3, maxstep 1e-3
- 1 x BlockType:DiscretePulseGenerator
- 1 x BlockType:Gain
- 1 x BlockType:Mux
- 1 x BlockType:Scope
- 3 x BlockType:Sum
- 2 x BlockType:TransferFcn
- 2 x fl_lib/Electrical/Electrical Elements/Capacitor
- 2 x fl_lib/Electrical/Electrical Elements/Electrical Reference
- 2 x fl_lib/Electrical/Electrical Elements/Resistor
- 1 x fl_lib/Electrical/Electrical Sensors/Voltage Sensor
- 1 x fl_lib/Electrical/Electrical Sources/Controlled Voltage Source
- 1 x nesl_utility/PS-Simulink Converter
- 1 x nesl_utility/Simulink-PS Converter
- 1 x nesl_utility/Solver Configuration

## MotorThermalCircuitExample / MotorThermalCircuit
folder: %USERPROFILE%\Documents\MATLAB\Examples\R2026a\simscape\MotorThermalCircuitExample
solver VariableStepAuto, stop 1500, reltol 1e-3, abstol 1e-3, maxstep 10
- 1 x BlockType:Demux
- 4 x BlockType:From
- 1 x BlockType:FromFile
- 4 x BlockType:Goto
- 1 x BlockType:Scope
- 7 x fl_lib/Thermal/Thermal Elements/Conductive Heat Transfer
- 4 x fl_lib/Thermal/Thermal Elements/Convective Heat Transfer
- 7 x fl_lib/Thermal/Thermal Elements/Thermal Mass
- 3 x fl_lib/Thermal/Thermal Elements/Thermal Reference
- 1 x fl_lib/Thermal/Thermal Sensors/Temperature Sensor
- 3 x fl_lib/Thermal/Thermal Sources/Controlled Heat Flow Rate Source
- 1 x fl_lib/Thermal/Thermal Sources/Temperature Source
- 1 x nesl_utility/PS-Simulink Converter
- 3 x nesl_utility/Simulink-PS Converter
- 1 x nesl_utility/Solver Configuration

## HouseHeatingSystemExample / HouseHeatingSystem
folder: %USERPROFILE%\Documents\MATLAB\Examples\R2026a\simscape\HouseHeatingSystemExample
solver VariableStepAuto, stop 3600*50, reltol 1e-3, abstol 1e-3, maxstep 50
- 1 x BlockType:BusCreator
- 3 x BlockType:Constant
- 1 x BlockType:Demux
- 2 x BlockType:From
- 2 x BlockType:Gain
- 2 x BlockType:Goto
- 1 x BlockType:Integrator
- 1 x BlockType:ManualSwitch
- 1 x BlockType:Product
- 1 x BlockType:S-Function
- 1 x BlockType:Scope
- 1 x BlockType:Sin
- 1 x BlockType:Sum
- 1 x BlockType:Terminator
- 1 x BlockType:TransferFcn
- 6 x fl_lib/Thermal/Thermal Elements/Conductive Heat Transfer
- 6 x fl_lib/Thermal/Thermal Elements/Convective Heat Transfer
- 4 x fl_lib/Thermal/Thermal Elements/Thermal Mass
- 3 x fl_lib/Thermal/Thermal Elements/Thermal Reference
- 1 x fl_lib/Thermal/Thermal Sensors/Temperature Sensor
- 1 x fl_lib/Thermal/Thermal Sources/Controlled Heat Flow Rate Source
- 1 x fl_lib/Thermal/Thermal Sources/Controlled Temperature Source
- 1 x nesl_utility/PS-Simulink Converter
- 2 x nesl_utility/Simulink-PS Converter
- 1 x nesl_utility/Solver Configuration
