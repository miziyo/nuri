function fc_params_thermal()
% Friction clutch approximation (model = clutch)에서 보이는 Dog Clutch 매개변수와 값. PS와 conserving 둘 다.
load_system('sdl_lib');
linkages = {'sdl.enum.shift_linkage.PS', 'sdl.enum.shift_linkage.conserving'};
for k = 1:numel(linkages)
    model = 'fc_param_model';
    if bdIsLoaded(model), close_system(model, 0); end
    new_system(model);
    add_block('sdl_lib/Clutches/Dog Clutch', [model '/D'], 'model', 'sdl.enum.dog_clutch_model.clutch', ...
        'shift_linkage', linkages{k}, 'thermal_port', 'simscape.enum.thermaleffects.model');
    fprintf('== %s ==\n', linkages{k});
    names = get_param([model '/D'], 'MaskNames');
    visible = get_param([model '/D'], 'MaskVisibilities');
    prompts = get_param([model '/D'], 'MaskPrompts');
    values = get_param([model '/D'], 'MaskValues');
    styles = get_param([model '/D'], 'MaskStyles');
    for n = 1:numel(names)
        if strcmp(visible{n}, 'on') && ~endsWith(names{n}, '_unit') && ~endsWith(names{n}, '_conf')
            unit = '';
            index = find(strcmp(names, [names{n} '_unit']), 1);
            if ~isempty(index), unit = values{index}; end
            style = '';
            if startsWith(styles{n}, 'popup') || startsWith(styles{n}, 'combobox')
                style = styles{n};
            end
            fprintf('%s = %s %s | %s %s\n', names{n}, values{n}, unit, prompts{n}, style);
        end
    end
    ph = get_param([model '/D'], 'PortHandles');
    fprintf('ports LConn %d RConn %d\n', numel(ph.LConn), numel(ph.RConn));
    close_system(model, 0);
end
end
