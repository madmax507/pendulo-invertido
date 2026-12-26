% ABRIR_PIDTUNER  Modelo del péndulo y PID Tuner (requiere Control System Toolbox).
%
% PID Tuner no se conecta al péndulo: ajusta sobre este modelo. Al terminar, copia
% Kp, Ki y Kd a FurutaApp. Las dos ganancias del brazo NO salen de aquí: sin ellas
% el brazo llega a su límite en alrededor de 1 s. Empieza con 3 y 3.

% --- Medidas del montaje (aproximadas) ---
radioBrazo = 0.08;        % [m] eje del motor -> péndulo
largoPendulo = 0.135;     % [m] eje del péndulo -> punta, varilla uniforme sin masa añadida

% Con una masa añadida (kg) a cierta distancia del eje (m), rellena estos valores
masaVarilla = NaN;        % [kg] solo hace falta si masaExtra > 0
masaExtra = 0;            % [kg]
posicionExtra = 0;        % [m]

% --- Modelo ---
% Longitud equivalente = inercia / (masa x distancia al centro de masa)
if masaExtra > 0
    assert(~isnan(masaVarilla), 'Escribe la masa de la varilla (masaVarilla).');
    inercia = masaVarilla * largoPendulo^2 / 3 + masaExtra * posicionExtra^2;
    momento = masaVarilla * largoPendulo / 2 + masaExtra * posicionExtra;
    largoEquivalente = inercia / momento;
else
    largoEquivalente = 2 * largoPendulo / 3;
end
a = 9.81 / largoEquivalente;
b = radioBrazo / largoEquivalente;
% De la aceleración del brazo u al ángulo del péndulo, con el signo que usa PID Tuner
% (realimentación negativa). Con grados en ambos, las ganancias valen igual en la app.
G = tf(b, [1 0 -a]);
G.InputName = 'u';
G.OutputName = 'angulo';

fprintf('Kp mínimo para que no se caiga (teórico): %.0f\n', a / b);

% --- Punto de partida ---
filtroD = 0.01;           % [s] el mismo filtro de la derivada que usa el firmware
opciones = pidtuneOptions('PhaseMargin', 60, 'NumUnstablePoles', 1);
sugerido = pidtune(G, 'PD', 15, opciones);
C0 = pid(sugerido.Kp, 0, sugerido.Kd, filtroD);
fprintf('Sugerido: Kp = %.0f, Ki = 0, Kd = %.1f  (brazo: 3 y 3)\n', C0.Kp, C0.Kd);
fprintf('Estable en el modelo: %d\n', isstable(feedback(C0 * G, 1)));

pidTuner(G, C0);
