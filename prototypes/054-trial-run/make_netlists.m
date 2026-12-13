function make_netlists(output_folder)
% 054 시운전: 예제 모델마다 깨끗한 기본 작업 공간에서 넷리스트를 만든다.
% 철 막대 예제의 매개변수는 예제 스크립트의 정의를 그대로 옮긴다.
examples = fullfile(getenv('USERPROFILE'), 'Documents', 'MATLAB', 'Examples', 'R2026a', 'simscape');
models = {
    'SimpleMechanicalSystemExample', 'SimpleMechanicalSystem'
    'MechanicalSystemWithTranslationalHardStopExample', 'MechanicalSystemWithTranslationalHardStop'
    'MechanicalRotationalSystemWithStickSlipMotionExample', 'MechanicalRotationalSystemWithStickSlipMotion'
    'MassSpringDamperWithControllerExample', 'MassSpringDamperWithController'
    'RCCircuitInSimulinkAndSimscapeExample', 'RCCircuitInSimulinkAndSimscape'
    'CascadedRCCircuitInSimulinkAndSimscapeExample', 'CascadedRCCircuitInSimulinkAndSimscape'
    'MotorThermalCircuitExample', 'MotorThermalCircuit'
    'HouseHeatingSystemExample', 'HouseHeatingSystem'
    'HeatConductionThroughIronRodExample', 'HeatConductionThroughIronRodLumped'
    'HeatConductionThroughIronRodExample', 'HeatConductionThroughIronRodSegmented'
    };
old = pwd;
for i = 1:size(models, 1)
    evalin('base', 'clear');
    bdclose('all');
    cd(fullfile(examples, models{i, 1}));
    if startsWith(models{i, 2}, 'HeatConduction')
        evalin('base', iron_rod_parameters());
    end
    try
        netlist([models{i, 2} '.slx'], fullfile(output_folder, [models{i, 2} '.txt']));
        fprintf('%s ok\n', models{i, 2});
    catch e
        fprintf('%s FAILED %s\n', models{i, 2}, e.message);
    end
    cd(old);
end
end

function text = iron_rod_parameters()
text = ['T_air = 20; T_base = 100; T_init = T_air; L = 0.2; D = 0.025; A = pi*D^2/4; ' ...
    'A_cyl = pi*D*L; rho = 7800; k = 80.2; h = 32.1; c = 447; m = rho*A*L; num_segments = 9;'];
end
