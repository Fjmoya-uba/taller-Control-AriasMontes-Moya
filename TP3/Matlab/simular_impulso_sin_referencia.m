% a todo esto hay que revisarlo con la nueva forma que tiene Lucas me
% parece o por lo menos que sea más legible, pero bueno, de momento lo dejo
% así.

%% Paso 1. Preparar el modelo de la planta y la ganancia del regulador
% Estados: [theta; omega; posicion; velocidad] en rad, rad/s, cm y cm/s.
% Entrada: variacion del ancho de pulso respecto del equilibrio [us].
Ts = 0.02;

% Mismo modelo nominal que en controlador_sin_referencia.m.
a0 = 967.5;
a1 = 50.12;
b0 = 36.82*pi/180;
a_carrito = 3.2683171;
k_carrito = 13.487667*180/pi;

A = [0          1    0   0;
    -a0        -a1    0   0;
     0          0    0   1;
     k_carrito  0    0  -a_carrito];
B = [0; b0; 0; 0];
C = [1 0 0 0;
     0 0 1 0];  % Angulo y posicion medidos por el observador.

polos_controlador = [-4 -8 -20 -25];
K = place(A, B, polos_controlador);

% El pulso se mantiene constante entre actualizaciones del Arduino.
planta_discreta = c2d(ss(A, B, C, zeros(2,1)), Ts, 'zoh');
[Ad, Bd] = ssdata(planta_discreta);

%% Paso 2. Simular el lazo muestreado con el observador del Arduino
ruta_header = buscar_header_observador(fileparts(mfilename('fullpath')));
header = fileread(ruta_header);
ts_observador = leer_coeficientes(header, 'OBS_TS', 1, 1);
assert(abs(ts_observador - Ts) < 1e-6, ...
    'El periodo del observador debe coincidir con el de la simulacion.');
obs_ad = leer_coeficientes(header, 'OBS_AD', 4, 4);
obs_bu = leer_coeficientes(header, 'OBS_BU', 4, 1);
obs_by = leer_coeficientes(header, 'OBS_BY', 4, 2);

%% Paso 3. Ajustar los golpes a los picos de posicion del ensayo 02
carpeta_tp3 = fileparts(fileparts(fileparts(ruta_header)));
ruta_ensayo = fullfile(carpeta_tp3, 'Matlab', 'Mediciones', ...
    'controlador_sin_referencia_ensayo_02.mat');
ensayo = load(ruta_ensayo, 'out');
datos = ensayo.out;
tiempo_medido = datos.tout(:);
% Angulo de la IMU, giroscopio, posicion y velocidad por ventana de 100 ms.
estados_medidos = [datos.d1(:), datos.d3(:), datos.d5(:), datos.d7(:)];
sentidos = [1, -1];
etiquetas = {'Angulo [deg]', 'Velocidad angular [deg/s]', ...
    'Posicion [cm]', 'Velocidad del carro [cm/s]', 'Pulso aplicado [us]'};
escala = [180/pi, 180/pi, 1, 1];
ventana = [-0.5, 1.5];

figura = figure('Name', 'Ensayo 02 y simulacion', 'Color', 'white');
paneles = tiledlayout(figura, 5, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
xlabel(paneles, 'Tiempo respecto del pico de posicion [s]');
ejes = gobjects(5, 2);
simular = @(delta_v) simular_golpe( ...
    delta_v, Ts, Ad, Bd, C, K, obs_ad, obs_bu, obs_by);

for golpe = 1:numel(sentidos)
    sentido = sentidos(golpe);
    [~, k_medido] = max(sentido*estados_medidos(:,3));
    pico_medido = estados_medidos(k_medido,3);
    error_pico = @(amplitud) error_de_pico(simular, sentido*amplitud, pico_medido);
    % Primero ubicar el ajuste grueso. El redondeo del pulso puede
    % introducir pequenos saltos en el pico simulado.
    amplitudes = 0:5:150;  % [cm/s]
    [~, i] = min(arrayfun(error_pico, amplitudes));
    assert(i > 1 && i < numel(amplitudes), ...
        'El mejor ajuste quedo en el borde del rango de velocidades.');
    delta_v = sentido*fminbnd(error_pico, amplitudes(i-1), amplitudes(i+1));

    [t, x, ~, ~, u_aplicado] = simular(delta_v);
    [pico, k_pico] = max(sentido*x(3,:));
    pico = sentido*pico;
    fprintf(['Pico medido %+.2f cm | delta_v %+.2f cm/s | ' ...
        'pico simulado %+.3f cm a %.2f s\n'], ...
        pico_medido, delta_v, pico, t(k_pico));

    t_sim = t - t(k_pico);
    t_real = tiempo_medido - tiempo_medido(k_medido);
    dentro = t_real >= ventana(1) & t_real <= ventana(2);
    despues = t_real > 0 & t_real <= ventana(2);
    retorno_medido = sentido*min(sentido*estados_medidos(despues,3));
    retorno_simulado = sentido*min(sentido*x(3,t_sim > 0 & t_sim <= ventana(2)));
    fprintf('Extremo del retorno, ensayo %+.2f cm | simulacion %+.2f cm\n', ...
        retorno_medido, retorno_simulado);

    for estado = 1:4
        eje = nexttile(paneles, 2*(estado-1) + golpe);
        ejes(estado,golpe) = eje;
        plot(eje, t_real(dentro), escala(estado)*estados_medidos(dentro,estado), ...
            'LineWidth', 1.2);
        hold(eje, 'on');
        plot(eje, t_sim, escala(estado)*x(estado,:), '--', 'LineWidth', 1.2);
        ylabel(eje, etiquetas{estado});
        xline(eje, 0, ':');
        grid(eje, 'on');
    end
    title(ejes(1,golpe), sprintf('Pico medido %+.2f cm', pico_medido));
    legend(ejes(1,golpe), 'Ensayo 02', 'Simulacion', 'Location', 'best');
    legend(ejes(4,golpe), 'Ensayo (ventana de 100 ms)', ...
        'Velocidad simulada', 'Location', 'best');

    eje = nexttile(paneles, 8 + golpe);
    ejes(5,golpe) = eje;
    stairs(eje, t_real(dentro), datos.d9(dentro), 'LineWidth', 1.2);
    hold(eje, 'on');
    stairs(eje, t_sim, u_aplicado, '--', 'LineWidth', 1.2);
    ylabel(eje, etiquetas{5});
    xline(eje, 0, ':');
    grid(eje, 'on');
end
linkaxes(ejes(:), 'x');
xlim(ejes(1), ventana);

function error = error_de_pico(simular, delta_v, pico_medido)
    [~, x] = simular(delta_v);
    sentido = sign(pico_medido);
    error = abs(max(sentido*x(3,:)) - abs(pico_medido));
end

function [t, x, xhat, u_pedido, u_aplicado] = simular_golpe( ...
    delta_v, Ts, Ad, Bd, C, K, obs_ad, obs_bu, obs_by)
    pulso_centro = 1544;
    pulso_min = 1100;
    pulso_max = 2000;
    t = 0:Ts:3;
    x = zeros(4, numel(t));
    xhat = zeros(4, numel(t));
    u_pedido = zeros(size(t));
    u_aplicado = zeros(size(t));

    x(:,1) = [0; 0; 0; delta_v];
    estimacion = zeros(4,1);
    y_anterior = zeros(2,1);  % Mediciones antes del golpe, en equilibrio.
    historial_u = zeros(3,1); % Antes de actualizar: u[k-1], u[k-2], u[k-3].

    for k = 1:numel(t)
        y = C*x(:,k);
        estimacion = obs_ad*estimacion + ...
            obs_bu*(historial_u(2) + historial_u(3)) + obs_by*(y + y_anterior);
        xhat(:,k) = estimacion;

        u_pedido(k) = -K*estimacion;
        pulso = round(min(max(pulso_centro + u_pedido(k), pulso_min), pulso_max));
        u_aplicado(k) = pulso - pulso_centro;

        % Planta nominal ZOH. El retardo se aplica en la entrada del observador.
        if k < numel(t)
            x(:,k+1) = Ad*x(:,k) + Bd*u_aplicado(k);
        end
        y_anterior = y;
        historial_u = [u_aplicado(k); historial_u(1:2)];
    end
end

function ruta = buscar_header_observador(carpeta_script)
    ruta_relativa = fullfile('Arduino', 'control_sin_referencia', ...
        'coeficientes_observador_completo.h');
    origenes = {carpeta_script, pwd};
    try
        documento = matlab.desktop.editor.getActive;
        if ~isempty(documento) && ~isempty(documento.Filename)
            origenes{end+1} = fileparts(documento.Filename);
        end
    catch
        % En modo batch no hay un documento activo en el Editor.
    end

    for origen = 1:numel(origenes)
        carpeta = origenes{origen};
        while ~isempty(carpeta)
            ruta = fullfile(carpeta, ruta_relativa);
            if isfile(ruta)
                return;
            end
            ruta = fullfile(carpeta, 'TP3', ruta_relativa);
            if isfile(ruta)
                return;
            end
            padre = fileparts(carpeta);
            if strcmp(padre, carpeta)
                break;
            end
            carpeta = padre;
        end
    end

    if usejava('desktop')
        [archivo, carpeta] = uigetfile('coeficientes_observador_completo.h', ...
            'Elegir el encabezado de Arduino/control_sin_referencia');
        if ~isequal(archivo, 0)
            ruta = fullfile(carpeta, archivo);
            return;
        end
    end
    error('No se encontro %s. Ejecuta el script desde el proyecto TP3.', ruta_relativa);
end

function coeficientes = leer_coeficientes(header, nombre, filas, columnas)
    patron = ['\<', nombre, '\>(?:\s*\[\d+\])*\s*=\s*([^;]+);'];
    declaracion = regexp(header, patron, 'tokens', 'once');
    assert(~isempty(declaracion), 'No se encontro %s en el header.', nombre);
    numeros = regexp(declaracion{1}, ...
        '[-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?', 'match');
    assert(numel(numeros) == filas*columnas, ...
        'Cantidad inesperada de coeficientes para %s.', nombre);
    % En el header de C los coeficientes aparecen por filas.
    coeficientes = reshape(str2double(numeros), columnas, filas).';
end
