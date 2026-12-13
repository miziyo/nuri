function catalog_examples(output_file)
% 054 시운전: Simscape 공식 예제를 내려받아 (openExample) 쓰인 블록과 풀이 설정을 적는다.
ids = {'SimpleMechanicalSystemExample', 'MassSpringDamperWithControllerExample', ...
    'MechanicalSystemWithTranslationalHardStopExample', 'MechanicalRotationalSystemWithStickSlipMotionExample', ...
    'RCCircuitInSimulinkAndSimscapeExample', 'CascadedRCCircuitInSimulinkAndSimscapeExample', ...
    'HeatConductionThroughIronRodExample', 'MotorThermalCircuitExample', 'HouseHeatingSystemExample'};
fid = fopen(output_file, 'w');
old = pwd;
for i = 1:numel(ids)
    before = find_system('type', 'block_diagram');
    try
        openExample(['simscape/' ids{i}]);
    catch e
        fprintf(fid, '## %s\nFAILED: %s\n\n', ids{i}, e.message);
        continue
    end
    folder = pwd;
    after = find_system('type', 'block_diagram');
    models = setdiff(after, before);
    models = models(~ismember(models, {'simscape', 'sdl_lib', 'nesl_utility', 'fl_lib', 'simulink', 'ee_lib', 'sm_lib'}));
    for m = 1:numel(models)
        model = models{m};
        fprintf(fid, '## %s / %s\nfolder: %s\n', ids{i}, model, strrep(folder, getenv('USERPROFILE'), '%USERPROFILE%'));
        fprintf(fid, 'solver %s, stop %s, reltol %s, abstol %s, maxstep %s\n', get_param(model, 'Solver'), ...
            get_param(model, 'StopTime'), get_param(model, 'RelTol'), get_param(model, 'AbsTol'), get_param(model, 'MaxStep'));
        blocks = find_system(model, 'LookUnderMasks', 'all', 'FollowLinks', 'on', 'Type', 'block');
        kinds = {};
        for b = 1:numel(blocks)
            ref = get_param(blocks{b}, 'ReferenceBlock');
            if isempty(ref)
                kind = ['BlockType:' get_param(blocks{b}, 'BlockType')];
            else
                kind = strrep(ref, newline, ' ');
            end
            kinds{end + 1} = kind; %#ok<AGROW>
        end
        [u, ~, k] = unique(kinds);
        counts = accumarray(k(:), 1);
        for b = 1:numel(u)
            fprintf(fid, '- %d x %s\n', counts(b), u{b});
        end
        fprintf(fid, '\n');
    end
    cd(old);
end
fclose(fid);
end
