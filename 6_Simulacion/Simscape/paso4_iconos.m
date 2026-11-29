%% PASO 4 (estetica) - Poner la foto isometrica de cada pieza en su bloque
% Correr con Delta_organizado.slx ABIERTO:  run('paso4_iconos.m')
% Solo cambia el dibujo de los bloques (mascara con imagen). No toca geometria, masas ni juntas.
% Las fotos estan en lab4/CAD (iso_*.png); esa carpeta ya la agrega el modelo al abrirse (PreLoadFcn).
mdl = 'Delta_organizado';
lado = 70;                                   % tamano del bloque en pixeles (cambialo si se ve muy grande)
piezas = {'BASE','iso_base.png'; 'PLATAFORMA','iso_plataforma.png'};
for i = 1:3
    piezas(end+1,:) = {sprintf('BRAZO_%d',i),     'iso_brazo.png'};
    piezas(end+1,:) = {sprintf('ANTEBRAZO_%d',i), 'iso_antebrazo.png'};
    piezas(end+1,:) = {sprintf('CODO_%d',i),      'iso_cruceta.png'};
    piezas(end+1,:) = {sprintf('MUNECA_%d',i),    'iso_cruceta.png'};
end
for k = 1:size(piezas,1)
    b = [mdl '/' piezas{k,1}];
    if isempty(Simulink.Mask.get(b)), Simulink.Mask.create(b); end
    set_param(b, 'MaskDisplay', sprintf('image(imread(''%s''))', piezas{k,2}), ...
                 'MaskIconOpaque', 'opaque', 'MaskIconFrame', 'on');
    p = get_param(b, 'Position'); c = [(p(1)+p(3))/2, (p(2)+p(4))/2];      % agrandar desde el centro
    set_param(b, 'Position', round([c-lado/2, c+lado/2]));
end
fprintf('Listo: %d bloques con foto. Revisa y guarda con Ctrl+S si te gusta.\n', size(piezas,1));
