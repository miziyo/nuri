function dm_params()
% Dynamic modal 모델에서 보이는 Dog Clutch 매개변수와 값.
load_system('sdl_lib');
model = 'dm_param_model';
if bdIsLoaded(model), close_system(model, 0); end
new_system(model);
add_block('sdl_lib/Clutches/Dog Clutch', [model '/D'], 'model', 'sdl.enum.dog_clutch_model.dynamicmodal', ...
    'shift_linkage', 'sdl.enum.shift_linkage.conserving');
names = get_param([model '/D'], 'MaskNames');
visible = get_param([model '/D'], 'MaskVisibilities');
prompts = get_param([model '/D'], 'MaskPrompts');
values = get_param([model '/D'], 'MaskValues');
for k = 1:numel(names)
    if strcmp(visible{k}, 'on') && ~endsWith(names{k}, '_unit') && ~endsWith(names{k}, '_conf')
        unit = '';
        index = find(strcmp(names, [names{k} '_unit']), 1);
        if ~isempty(index), unit = values{index}; end
        fprintf('%s = %s %s | %s\n', names{k}, values{k}, unit, prompts{k});
    end
end
close_system(model, 0);
end
