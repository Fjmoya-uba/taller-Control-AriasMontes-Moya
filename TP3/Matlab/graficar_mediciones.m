%% Visualizar multiples senales agrupadas en distintos subplots
% Ejecutar, elegir el archivo, la variable de tiempo y los grupos de senales.
% MAT: vectores guardados directamente o dentro de la estructura out.
% CSV/TXT: una columna de tiempo y una columna por cada senal.
clear; clc;

%% 1. Elegir y leer el archivo
[archivo, carpeta] = uigetfile( ...
    {'*.mat;*.csv;*.txt', 'Mediciones (*.mat, *.csv, *.txt)'}, ...
    'Elegir archivo de mediciones');
if isequal(archivo, 0)
    return;
end
ruta = fullfile(carpeta, archivo);
[~, nombre_archivo, extension] = fileparts(archivo);

titulo = strrep(nombre_archivo, '_', ' ');
etiqueta_tiempo = '';
etiquetas = struct();
orden_sugerido = {};
if strcmpi(extension, '.mat') && strcmpi(nombre_archivo, 'mediciones_dinamica_carrito_1_corregida')
    titulo = 'Dinámica del carrito | Ensayo 1 corregido';
    etiqueta_tiempo = 'Tiempo [s]';
    etiquetas.d1 = 'Ángulo corregido [°]';
    etiquetas.d2 = 'Distancia medida [cm]';
    etiquetas.d3 = 'Pulso de mando del servo [µs]';
    orden_sugerido = {'d1', 'd2', 'd3'};
end

if strcmpi(extension, '.mat')
    datos = load(ruta);
    if isfield(datos, 'out')
        datos = datos.out;
    end
    nombres = fieldnames(datos);
else
    tabla = readtable(ruta);
    datos = table2struct(tabla, 'ToScalar', true);
    nombres = fieldnames(datos);
end

%% 2. Filtrar variables numericas que sean vectores
disponibles = {};
for k = 1:numel(nombres)
    valor = datos.(nombres{k});
    if isnumeric(valor) && isreal(valor) && isvector(valor) && numel(valor) > 1
        disponibles{end+1} = nombres{k};
    end
end
assert(numel(disponibles) >= 2, ...
    'Se necesitan al menos un vector de tiempo y una senal numerica.');

%% 3. Elegir la variable de tiempo
opcion_tiempo = find(strcmp(disponibles, 'tout'), 1);
if isempty(opcion_tiempo)
    opcion_tiempo = 1;
end
[seleccion, aceptado] = listdlg('PromptString', 'Elegir la variable de tiempo:', ...
    'ListString', disponibles, 'SelectionMode', 'single', ...
    'InitialValue', opcion_tiempo, 'ListSize', [350 220]);
if ~aceptado
    return;
end
nombre_tiempo = disponibles{seleccion};
tiempo = double(datos.(nombre_tiempo));
tiempo = tiempo(:);
assert(all(isfinite(tiempo)) && all(diff(tiempo) > 0), ...
    'El tiempo debe contener valores finitos y estar ordenado de menor a mayor.');

% Filtrar senales con la misma cantidad de muestras que el tiempo
senales = {};
for k = 1:numel(disponibles)
    nombre = disponibles{k};
    if ~strcmp(nombre, nombre_tiempo) && numel(datos.(nombre)) == numel(tiempo)
        senales{end+1} = nombre;
    end
end
assert(~isempty(senales), 'No hay senales con la misma longitud que el tiempo.');

etiquetas_senales = senales;
for s = 1:numel(senales)
    if isfield(etiquetas, senales{s})
        etiquetas_senales{s} = etiquetas.(senales{s});
    end
end
opciones_senales = senales;
for s = find(~strcmp(senales, etiquetas_senales))
    opciones_senales{s} = sprintf('%s — %s', senales{s}, etiquetas_senales{s});
end
if isempty(etiqueta_tiempo) || ~strcmp(nombre_tiempo, 'tout')
    etiqueta_tiempo = ['Tiempo (' nombre_tiempo ')'];
end

%% 4. Configurar cantidad de subplots y senales por cada uno
orden_sugerido = orden_sugerido(ismember(orden_sugerido, senales));
filas_sugeridas = numel(orden_sugerido);
if filas_sugeridas == 0
    filas_sugeridas = min(2, numel(senales));
end
respuesta = inputdlg({'Cantidad de graficos apilados (filas):'}, ...
    'Configuracion de Layout', [1 40], {num2str(filas_sugeridas)});
if isempty(respuesta)
    return;
end
num_graficos = round(str2double(respuesta{1}));
assert(~isnan(num_graficos) && num_graficos >= 1 && num_graficos <= 10, ...
    'Ingrese un numero valido de graficos entre 1 y 10.');

grupos_senales = cell(num_graficos, 1);
for g = 1:num_graficos
    seleccion_inicial = min(g, numel(senales));
    if g <= numel(orden_sugerido)
        seleccion_inicial = find(strcmp(senales, orden_sugerido{g}), 1);
    end
    prompt = sprintf('Grafico %d de %d: Elegir senales (Ctrl/Shift para varias):', g, num_graficos);
    [sel_g, aceptado] = listdlg( ...
        'PromptString', prompt, ...
        'ListString', opciones_senales, 'SelectionMode', 'multiple', ...
        'InitialValue', seleccion_inicial, 'ListSize', [400 240]);
    if ~aceptado || isempty(sel_g)
        return;
    end
    grupos_senales{g} = sel_g(:).';
end

% Editar una sola vez la etiqueta de cada señal seleccionada.
elegidas = unique([grupos_senales{:}], 'stable');
preguntas = {'Título de la figura', 'Etiqueta del eje X'};
valores = {titulo, etiqueta_tiempo};
for s = elegidas
    preguntas{end+1} = ['Etiqueta para ' senales{s}];
    valores{end+1} = etiquetas_senales{s};
end
respuesta = inputdlg(preguntas, 'Título y etiquetas', [1 60], valores);
if isempty(respuesta)
    return;
end
etiquetas_senales(elegidas) = respuesta(3:end).';

%% 5. Graficar cada grupo en su propio subplot con eje X sincronizado
figura = figure('Name', archivo, 'Color', 'white');
distribucion = tiledlayout(figura, num_graficos, 1, ...
    'TileSpacing', 'compact', 'Padding', 'compact');
ejes = gobjects(num_graficos, 1);

for g = 1:num_graficos
    eje = nexttile(distribucion);
    ejes(g) = eje;
    hold(eje, 'on');
    lista_actual = grupos_senales{g};
    for s = lista_actual
        medicion = double(datos.(senales{s}));
        plot(eje, tiempo, medicion(:), 'LineWidth', 1.3, ...
            'DisplayName', etiquetas_senales{s});
    end
    hold(eje, 'off');
    grid(eje, 'on');
    eje.Box = 'off';
    if g < num_graficos
        eje.XTickLabel = [];
    end

    if numel(lista_actual) == 1
        ylabel(eje, etiquetas_senales{lista_actual}, 'Interpreter', 'none');
    else
        legend(eje, 'show', 'Interpreter', 'none', 'Location', 'best');
    end
end

xlabel(distribucion, respuesta{2}, 'Interpreter', 'none');
linkaxes(ejes, 'x');
title(distribucion, respuesta{1}, 'Interpreter', 'none');

fprintf('Archivo: %s | Muestras: %d | Tiempo: %.3f a %.3f s\n', ...
    archivo, numel(tiempo), tiempo(1), tiempo(end));
