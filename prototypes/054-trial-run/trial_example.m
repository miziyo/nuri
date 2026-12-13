function example = trial_example(name)
% 054 시운전: 예제 하나의 정의 (예제 폴더, 모델, 준비 코드, 비교 변수, 출력 시각).
% 반환 구조체 필드: folder, model, setup, signals (n x 3 셀: 블록 경로, 변수, 단위),
% times [s], nuri_columns (Nuri 출력 열 이름, signals와 같은 순서), case_file (저장소 기준 상대 경로).
switch name
    case 'iron_rod_lumped'
        folder = 'HeatConductionThroughIronRodExample';
        model = 'HeatConductionThroughIronRodLumped';
        setup = iron_rod_parameters();
        signals = {'Rod/Thermal Mass', 'T', 'K'; 'Sensor/Heat Flow Rate Sensor', 'Q', 'W'};
        times = 0:10:2500;
        nuri_columns = {'rod:1', 'rod:2'};
    case 'simple_mechanical'
        folder = 'SimpleMechanicalSystemExample';
        model = 'SimpleMechanicalSystem';
        setup = '';
        signals = {'Mass', 'v', 'm/s'; 'LeverC Spring', 'x', 'm'; 'GearBO Spring', 'w', 'rad/s'; 'GearBO Spring', 'phi', 'rad'};
        times = 0:0.01:10;
        nuri_columns = {'net:1', 'net:2', 'net:3', 'net:4'};
    case 'hard_stop'
        folder = 'MechanicalSystemWithTranslationalHardStopExample';
        model = 'MechanicalSystemWithTranslationalHardStop';
        setup = '';
        signals = {'Mass 1', 'v', 'm/s'; 'Mass 2', 'v', 'm/s'; 'Translational Hard Stop', 'x', 'm'; ...
            'Translational Hard Stop', 'f', 'N'};
        times = 0:0.01:40;
        nuri_columns = {'net:1', 'net:3', '', ''};
    case 'stick_slip'
        folder = 'MechanicalRotationalSystemWithStickSlipMotionExample';
        model = 'MechanicalRotationalSystemWithStickSlipMotion';
        setup = '';
        signals = {'Inertia', 'w', 'rad/s'; 'Rotational Spring', 'phi', 'rad'; 'Rotational Friction', 't', 'N*m'};
        times = 0:0.01:10;
        nuri_columns = {'net:1', 'net:2', ''};
    case 'msd_controller'
        folder = 'MassSpringDamperWithControllerExample';
        model = 'MassSpringDamperWithController';
        setup = '';
        signals = {'Mass', 'v', 'm/s'; 'Spring', 'x', 'm'};
        times = 0:0.01:10;
        nuri_columns = {'net:1', 'net:2'};
    case 'rc_circuit'
        folder = 'RCCircuitInSimulinkAndSimscapeExample';
        model = 'RCCircuitInSimulinkAndSimscape';
        setup = '';
        signals = {'C1', 'v', 'V'};
        times = 0:1e-5:0.02;
        nuri_columns = {'net:1'};
    case 'rc_cascaded'
        folder = 'CascadedRCCircuitInSimulinkAndSimscapeExample';
        model = 'CascadedRCCircuitInSimulinkAndSimscape';
        setup = '';
        signals = {'C2', 'v', 'V'; 'C1', 'v', 'V'};
        times = 0:1e-5:0.02;
        nuri_columns = {'net:1', ''};
    case 'iron_rod_segmented'
        folder = 'HeatConductionThroughIronRodExample';
        model = 'HeatConductionThroughIronRodSegmented';
        setup = iron_rod_parameters();
        signals = {'Segmented Rod/Thermal Mass 1', 'T', 'K'; 'Segmented Rod/Thermal Mass 3', 'T', 'K'; ...
            'Segmented Rod/Thermal Mass 5', 'T', 'K'; 'Segmented Rod/Thermal Mass 7', 'T', 'K'; ...
            'Segmented Rod/Thermal Mass 9', 'T', 'K'; 'Sensor/Heat Flow Rate Sensor', 'Q', 'W'};
        times = 0:10:2500;
        nuri_columns = {'rod:1', 'rod:2', 'rod:3', 'rod:4', 'rod:5', 'rod:6'};
    case 'motor_thermal'
        folder = 'MotorThermalCircuitExample';
        model = 'MotorThermalCircuit';
        setup = '';
        signals = {'Winding Thermal Mass', 'T', 'K'; 'Stator Iron Thermal Mass', 'T', 'K'; ...
            'Rotor Thermal Mass', 'T', 'K'; 'Motor Case Thermal Mass', 'T', 'K'; ...
            'Flange Thermal Mass', 'T', 'K'; 'Bearing PlateF Thermal Mass', 'T', 'K'; ...
            'Bearing PlateR Thermal Mass', 'T', 'K'};
        times = 0:2:1500;
        nuri_columns = {'motor:1', 'motor:2', 'motor:3', 'motor:4', 'motor:5', 'motor:6', 'motor:7'};
    otherwise
        error('trial_example:name', 'unknown example %s', name);
end
example = struct('folder', folder, 'model', model, 'setup', setup, 'times', times);
example.signals = signals;
example.nuri_columns = nuri_columns;
if startsWith(name, 'motor_thermal')
    example.case_file = fullfile('prototypes', '054-trial-run', 'local', [name '.toml']);
else
    example.case_file = fullfile('prototypes', '054-trial-run', 'cases', [name '.toml']);
end
end

function text = iron_rod_parameters()
text = ['T_air = 20; T_base = 100; T_init = T_air; L = 0.2; D = 0.025; A = pi*D^2/4; ' ...
    'A_cyl = pi*D*L; rho = 7800; k = 80.2; h = 32.1; c = 447; m = rho*A*L; num_segments = 9;'];
end
