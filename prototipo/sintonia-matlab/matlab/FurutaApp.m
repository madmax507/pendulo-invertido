classdef FurutaApp < handle
    % FURUTAAPP  Sintonización MANUAL del PID del péndulo de Furuta en tiempo real.
    %
    %   Uso:   app = FurutaApp;
    %
    % Requiere el firmware furuta_sintonia en el ESP32. Usa solo MATLAB base
    % (uifigure, serialport, timer). Probada en R2026b.
    %
    % Teclas: Esc = PARO.

    properties (Constant, Access = private)
        BAUDIOS = 921600;
        PERIODO_TIMER = 0.05;      % [s] lectura serie y envío
        PERIODO_LATIDO = 0.1;      % [s] el ESP32 se apaga si pasan 0.5 s sin recibir
        PERIODO_GRAFICA = 0.1;     % [s]
        VENTANA = 10;              % [s] visibles en las gráficas
        NOMBRES = {'Kp', 'Ki', 'Kd', 'K brazo (posición)', 'K brazo (velocidad)'};
        CAMPOS = {'kp', 'ki', 'kd', 'kbp', 'kbv'};
        % Rangos iniciales de los deslizadores (editables en la ventana)
        RANGO_INICIAL = [0 600; 0 500; 0 60; 0 20; 0 20];
        ESTADOS = {'EN REPOSO (motor apagado)', 'ARMADO: acerca el péndulo a la vertical', ...
                   'EQUILIBRANDO', 'PRUEBA DE MOTOR', 'SWING-UP: levantando el péndulo', ...
                   'MIDIENDO PERIODO: separa el péndulo 15-30° y suéltalo'};
        FALLAS = {'', 'Se apagó: el péndulo pasó de 20°', ...
                  'Se apagó: el brazo llegó a su límite (±270°)', ...
                  'Se apagó: se perdió la comunicación', ...
                  'Se apagó: el swing-up no logró atrapar el péndulo en 30 s', ...
                  'No se pudo medir el periodo: repite soltando el péndulo desde 15-30°'};
    end

    properties (Access = private)
        % Interfaz
        fig
        listaPuertos
        btnActualizar
        btnConectar
        btnIniciar
        btnParo
        btnLevantar
        campoFuerza
        campoEnergia
        btnEnergia
        btnMedir
        btnEscalar
        lblEnergia
        lblEstado
        lblMedidas
        lblMensaje
        campoMin = cell(5, 1)
        campoMax = cell(5, 1)
        campoValor = cell(5, 1)
        deslizador = cell(5, 1)
        lblEsp = cell(5, 1)
        chkVivo
        chkRecuperar
        recuperacionesEsp = 0      % caídas recuperadas que informó el ESP32
        btnAplicar
        listaJuegos
        btnGuardar
        btnCargar
        btnVertical
        btnColgando
        btnPrueba
        chkInvEncoder
        chkInvMotor
        btnExportar
        btnCaptura
        btnVista
        lblResumen
        marcas = gobjects(0)       % líneas de cambios de ganancia en la revisión
        revisando = false          % true = las gráficas muestran la última prueba completa
        ejes = gobjects(3, 1)
        curvas = gobjects(3, 1)

        % Comunicación
        puerto = []                % objeto serialport ([] = desconectado)
        reloj = []                 % timer
        resto = ''                 % línea incompleta recibida
        tLatido                    % tic del último latido
        tGrafica                   % tic del último redibujado
        tDatos                     % tic de la última muestra recibida
        pendienteEnvio = false     % hay ganancias por enviar (envío en vivo)

        % Estado informado por el ESP32
        estado = 0
        gananciasEsp = nan(1, 5)
        energiaEsp = NaN
        energiaSincronizada = false   % el campo ya tomó el valor del ESP32 al conectar

        % Datos: columnas [t estado alfa brazo u vel]
        historia = zeros(0, 6)
        hayDatosNuevos = false

        % Registro de la prueba: [t estado alfa brazo u vel kp ki kd kbp kbv]
        registro = zeros(0, 11)
        nRegistro = 0
        grabando = false
        juegoPrueba = 'sin_nombre'
        pruebaSinExportar = false

        carpeta
    end

    methods
        function app = FurutaApp()
            app.carpeta = fileparts(mfilename('fullpath'));
            app.construir();
            app.actualizarPuertos();
            app.cargarListaJuegos();
            app.habilitarControles();
        end

        function delete(app)
            app.desconectar();
            if ~isempty(app.fig) && isvalid(app.fig)
                delete(app.fig);
            end
        end
    end

    %% Construcción de la ventana
    methods (Access = private)
        function construir(app)
            app.fig = uifigure('Name', 'Péndulo de Furuta - sintonía manual', ...
                'Position', [50 50 1300 760], ...
                'CloseRequestFcn', @(~, ~) delete(app), ...
                'WindowKeyPressFcn', @(~, ev) app.tecla(ev));

            principal = uigridlayout(app.fig, [1 2]);
            principal.ColumnWidth = {620, '1x'};

            izq = uigridlayout(principal, [11 1]);
            izq.Layout.Column = 1;
            izq.RowHeight = {30, 70, 26, 22, 230, 30, 30, 30, 30, 30, '1x'};
            izq.Padding = [0 0 0 0];

            % 1) Conexión
            g = app.fila(izq, 1, {50, '1x', 100, 110});
            uilabel(g, 'Text', 'Puerto:');
            app.listaPuertos = uidropdown(g, 'Items', {'(ninguno)'});
            app.btnActualizar = uibutton(g, 'Text', 'Actualizar', ...
                'ButtonPushedFcn', @(~, ~) app.actualizarPuertos());
            app.btnConectar = uibutton(g, 'Text', 'Conectar', ...
                'ButtonPushedFcn', @(~, ~) app.alternarConexion());

            % 2) Iniciar y PARO
            g = app.fila(izq, 2, {'1x', '1x', '2x'});
            app.btnIniciar = uibutton(g, 'Text', 'INICIAR', 'FontSize', 18, 'FontWeight', 'bold', ...
                'ButtonPushedFcn', @(~, ~) app.iniciar());
            app.btnLevantar = uibutton(g, 'Text', 'SWING-UP', 'FontSize', 18, 'FontWeight', 'bold', ...
                'ButtonPushedFcn', @(~, ~) app.levantar());
            app.btnParo = uibutton(g, 'Text', 'PARO  (Esc)', 'FontSize', 28, 'FontWeight', 'bold', ...
                'BackgroundColor', [0.80 0.05 0.05], 'FontColor', [1 1 1], ...
                'ButtonPushedFcn', @(~, ~) app.paro());

            % 3 y 4) Estado
            app.lblEstado = uilabel(izq, 'Text', 'Sin conexión', 'FontWeight', 'bold', 'FontSize', 15);
            app.lblEstado.Layout.Row = 3;
            app.lblMedidas = uilabel(izq, 'Text', '');
            app.lblMedidas.Layout.Row = 4;

            % 5) Ganancias
            tabla = uigridlayout(izq, [6 6]);
            tabla.Layout.Row = 5;
            tabla.ColumnWidth = {125, 55, '1x', 55, 75, 70};
            tabla.RowHeight = {20, 30, 30, 30, 30, 30};
            tabla.Padding = [0 0 0 0];
            tabla.ColumnSpacing = 8;
            titulos = {'Ganancia', 'Mín', '', 'Máx', 'Valor', 'En ESP32'};
            for c = 1:6
                l = uilabel(tabla, 'Text', titulos{c}, 'FontWeight', 'bold');
                l.Layout.Row = 1;
                l.Layout.Column = c;
            end
            for k = 1:5
                r = app.RANGO_INICIAL(k, :);
                l = uilabel(tabla, 'Text', app.NOMBRES{k});
                l.Layout.Row = k + 1;
                l.Layout.Column = 1;

                app.campoMin{k} = uieditfield(tabla, 'numeric', 'Value', r(1), ...
                    'ValueChangedFcn', @(~, ev) app.cambiarRango(k, ev));
                app.campoMin{k}.Layout.Row = k + 1;
                app.campoMin{k}.Layout.Column = 2;

                app.deslizador{k} = uislider(tabla, 'Limits', r, 'Value', 0, ...
                    'MajorTicks', [], 'MinorTicks', [], ...
                    'ValueChangingFcn', @(~, ev) app.moverDeslizador(k, ev.Value), ...
                    'ValueChangedFcn', @(~, ev) app.moverDeslizador(k, ev.Value));
                app.deslizador{k}.Layout.Row = k + 1;
                app.deslizador{k}.Layout.Column = 3;

                app.campoMax{k} = uieditfield(tabla, 'numeric', 'Value', r(2), ...
                    'ValueChangedFcn', @(~, ev) app.cambiarRango(k, ev));
                app.campoMax{k}.Layout.Row = k + 1;
                app.campoMax{k}.Layout.Column = 4;

                app.campoValor{k} = uieditfield(tabla, 'numeric', 'Value', 0, 'Limits', r, ...
                    'ValueDisplayFormat', '%.6g', ...
                    'ValueChangedFcn', @(~, ev) app.escribirValor(k, ev.Value));
                app.campoValor{k}.Layout.Row = k + 1;
                app.campoValor{k}.Layout.Column = 5;

                app.lblEsp{k} = uilabel(tabla, 'Text', '-');
                app.lblEsp{k}.Layout.Row = k + 1;
                app.lblEsp{k}.Layout.Column = 6;
            end

            % 6) Aplicar / en vivo
            g = app.fila(izq, 6, {90, 105, '1x', 105, 60});
            app.btnAplicar = uibutton(g, 'Text', 'Aplicar', 'FontWeight', 'bold', ...
                'ButtonPushedFcn', @(~, ~) app.aplicar());
            app.chkVivo = uicheckbox(g, 'Text', 'Envío en vivo', 'Value', false, ...
                'Tooltip', 'Envía las ganancias al mover el deslizador', ...
                'ValueChangedFcn', @(~, ~) app.cambiarVivo());
            app.chkRecuperar = uicheckbox(g, 'Text', 'Si se cae, volver a subir', 'FontWeight', 'bold', ...
                'Value', getpref('FurutaApp', 'recuperar', false), ...
                'Tooltip', ['Si se cae equilibrando, en vez de apagarse lo calma abajo y lo vuelve a subir ' ...
                            '(swing-up). Se detiene con PARO / Esc.'], ...
                'ValueChangedFcn', @(~, ~) app.cambiarRecuperar());
            uilabel(g, 'Text', 'Fuerza swing-up:', 'HorizontalAlignment', 'right');
            app.campoFuerza = uieditfield(g, 'numeric', 'Value', 3500, 'Limits', [0 5000], ...
                'ValueDisplayFormat', '%.0f', 'ValueChangedFcn', @(~, ~) app.cambiarFuerza());

            % 7) Juegos de ganancias
            g = app.fila(izq, 7, {50, '1x', 100, 100});
            uilabel(g, 'Text', 'Juego:');
            app.listaJuegos = uidropdown(g, 'Editable', 'on', 'Items', {'0g', '50g', '100g'}, 'Value', '0g');
            app.btnGuardar = uibutton(g, 'Text', 'Guardar', 'ButtonPushedFcn', @(~, ~) app.guardarJuego());
            app.btnCargar = uibutton(g, 'Text', 'Cargar', 'ButtonPushedFcn', @(~, ~) app.cargarJuego());

            % 8) Energía del swing-up: depende de la masa y la inercia del péndulo
            g = app.fila(izq, 8, {62, 58, 64, 155, 120, '1x'});
            uilabel(g, 'Text', 'A [1/s²]:', 'Tooltip', 'g / longitud equivalente = (2π / periodo colgando)²');
            app.campoEnergia = uieditfield(g, 'numeric', 'Value', 91, 'Limits', [20 400], ...
                'ValueDisplayFormat', '%.1f');
            app.btnEnergia = uibutton(g, 'Text', 'Enviar A', 'ButtonPushedFcn', @(~, ~) app.enviarEnergia(true));
            app.btnMedir = uibutton(g, 'Text', 'Medir periodo (colgando)', 'FontWeight', 'bold', ...
                'ButtonPushedFcn', @(~, ~) app.medirPeriodo());
            app.btnEscalar = uibutton(g, 'Text', 'Escalar ganancias', ...
                'Tooltip', 'Adapta las ganancias del juego 0g a la A de la casilla', ...
                'ButtonPushedFcn', @(~, ~) app.escalarGanancias());
            app.lblEnergia = uilabel(g, 'Text', 'ESP32: -');

            % 9) Calibración y verificación (solo en reposo)
            g = app.fila(izq, 9, {'1x', '1x', '1x', 110, 100});
            app.btnColgando = uibutton(g, 'Text', 'Colgando aquí', ...
                'ButtonPushedFcn', @(~, ~) app.enviar('Z'));
            app.btnVertical = uibutton(g, 'Text', 'Vertical aquí', ...
                'ButtonPushedFcn', @(~, ~) app.enviar('U'));
            app.btnPrueba = uibutton(g, 'Text', 'Probar motor', ...
                'ButtonPushedFcn', @(~, ~) app.enviar('T'));
            app.chkInvEncoder = uicheckbox(g, 'Text', 'Invertir encoder', ...
                'ValueChangedFcn', @(src, ~) app.enviar(sprintf('SE %d', src.Value)));
            app.chkInvMotor = uicheckbox(g, 'Text', 'Invertir motor', ...
                'ValueChangedFcn', @(src, ~) app.enviar(sprintf('SM %d', src.Value)));

            % 10) Exportar (CSV + gráfica PNG) y captura de la ventana
            g = app.fila(izq, 10, {'1x', 150, 140});
            app.btnExportar = uibutton(g, 'Text', 'Exportar última prueba (CSV + gráfica)', ...
                'ButtonPushedFcn', @(~, ~) app.exportar());
            app.btnCaptura = uibutton(g, 'Text', 'Captura de pantalla', ...
                'ButtonPushedFcn', @(~, ~) app.capturar());
            app.btnVista = uibutton(g, 'Text', 'Ver última prueba', ...
                'ButtonPushedFcn', @(~, ~) app.alternarVista());

            % 11) Mensajes
            app.lblMensaje = uilabel(izq, 'Text', ...
                'Deja el péndulo colgando quieto y pulsa Conectar.', ...
                'WordWrap', 'on', 'VerticalAlignment', 'top');
            app.lblMensaje.Layout.Row = 11;

            % Gráficas
            der = uigridlayout(principal, [4 1]);
            der.Layout.Column = 2;
            der.Padding = [0 0 0 0];
            der.RowHeight = {55, '1x', '1x', '1x'};
            app.lblResumen = uilabel(der, 'Text', 'EN VIVO (últimos 10 s)', ...
                'WordWrap', 'on', 'FontWeight', 'bold', 'VerticalAlignment', 'top');
            app.lblResumen.Layout.Row = 1;
            titulosG = {'Ángulo del péndulo (0 = arriba)', 'Posición del brazo', 'Salida de control u'};
            unidades = {'grados', 'grados', 'grados/s²'};
            limites = [20 NaN NaN];      % línea de apagado del péndulo
            for k = 1:3
                ax = uiaxes(der);
                ax.Layout.Row = k + 1;
                title(ax, titulosG{k});
                ylabel(ax, unidades{k});
                grid(ax, 'on');
                xlim(ax, [-app.VENTANA 0]);
                app.curvas(k) = line(ax, NaN, NaN, 'LineWidth', 1.2);
                if ~isnan(limites(k))
                    yline(ax, limites(k), 'r--');
                    yline(ax, -limites(k), 'r--');
                end
                app.ejes(k) = ax;
            end
            ylim(app.ejes(1), [-30 30]);
            xlabel(app.ejes(3), 'tiempo (s)');
        end

        function g = fila(~, padre, numeroFila, anchos)
            g = uigridlayout(padre, [1 numel(anchos)]);
            g.Layout.Row = numeroFila;
            g.ColumnWidth = anchos;
            g.RowHeight = {'1x'};
            g.Padding = [0 0 0 0];
        end
    end

    %% Conexión y comunicación
    methods (Access = private)
        function actualizarPuertos(app)
            lista = cellstr(serialportlist("available"));
            if isempty(lista)
                lista = {'(ninguno)'};
            end
            app.listaPuertos.Items = lista;
        end

        function alternarConexion(app)
            if isempty(app.puerto)
                app.conectar();
            else
                app.desconectar();
                app.mensaje('Desconectado.');
            end
        end

        function conectar(app)
            nombre = app.listaPuertos.Value;
            if strcmp(nombre, '(ninguno)')
                app.mensaje('No hay puerto seleccionado. Conecta el ESP32 y pulsa Actualizar.');
                return
            end
            app.btnConectar.Enable = 'off';
            app.mensaje(['Conectando con ' nombre '...']);
            drawnow
            try
                s = serialport(nombre, app.BAUDIOS, 'Timeout', 1);
                setRTS(s, false);
                setDTR(s, false);
                pause(2.5);                % el ESP32 puede reiniciarse al abrir el puerto
                flush(s);
                writeline(s, "?");
                texto = '';
                t = tic;
                while toc(t) < 1.5 && isempty(regexp(texto, '(^|\n)S,[^\n]*\n', 'once'))
                    n = s.NumBytesAvailable;
                    if n > 0
                        texto = [texto char(read(s, n, "char"))]; %#ok<AGROW>
                    end
                    pause(0.02);
                end
                if isempty(regexp(texto, '(^|\n)S,[^\n]*\n', 'once'))
                    delete(s);
                    error('FurutaApp:sinRespuesta', ...
                        'El puerto abre pero el ESP32 no responde. ¿Está cargado furuta_sintonia?');
                end
                app.puerto = s;
                app.resto = '';
                app.historia = zeros(0, 6);
                app.grabando = false;
                app.pendienteEnvio = false;
                app.energiaSincronizada = false;
                app.tLatido = tic;
                app.tGrafica = tic;
                app.tDatos = tic;
                app.procesarTexto(texto);
                app.reloj = timer('ExecutionMode', 'fixedSpacing', 'Period', app.PERIODO_TIMER, ...
                    'BusyMode', 'drop', 'TimerFcn', @(~, ~) app.ciclo());
                start(app.reloj);
                app.recuperacionesEsp = 0;
                app.enviarRecuperar();
                app.btnConectar.Text = 'Desconectar';
                app.mensaje(['Conectado. Comprueba que el ángulo marque cerca de ±180° con el péndulo ' ...
                    'colgando; si no, pulsa "Colgando aquí".']);
            catch err
                app.mensaje(['No se pudo conectar: ' err.message]);
            end
            app.btnConectar.Enable = 'on';
            app.habilitarControles();
        end

        function desconectar(app)
            if ~isempty(app.reloj)
                if isvalid(app.reloj)
                    stop(app.reloj);
                    delete(app.reloj);
                end
                app.reloj = [];
            end
            if ~isempty(app.puerto)
                try
                    writeline(app.puerto, "X");    % apagar antes de cerrar
                    pause(0.05);
                catch
                end
                delete(app.puerto);
                app.puerto = [];
            end
            app.grabando = false;
            app.estado = 0;
            app.gananciasEsp = nan(1, 5);
            app.energiaEsp = NaN;
            if ~isempty(app.fig) && isvalid(app.fig)
                app.btnConectar.Text = 'Conectar';
                app.lblEnergia.Text = 'ESP32: -';
                app.lblEstado.Text = 'Sin conexión';
                app.lblMedidas.Text = '';
                cellfun(@(l) set(l, 'Text', '-'), app.lblEsp);
                app.habilitarControles();
            end
        end

        function ok = enviar(app, linea)
            ok = false;
            if isempty(app.puerto)
                app.mensaje('Primero pulsa Conectar.');
                return
            end
            try
                writeline(app.puerto, linea);
                ok = true;
            catch err
                app.desconectar();
                app.mensaje(['Se perdió el puerto: ' err.message]);
            end
        end

        % Se ejecuta cada PERIODO_TIMER segundos
        function ciclo(app)
            if isempty(app.puerto) || ~isvalid(app.fig)
                return
            end
            try
                if toc(app.tLatido) >= app.PERIODO_LATIDO
                    writeline(app.puerto, "H");
                    app.tLatido = tic;
                end
                if app.pendienteEnvio
                    app.pendienteEnvio = false;
                    app.enviarGanancias();
                end
                if isempty(app.puerto)
                    return
                end
                n = app.puerto.NumBytesAvailable;
                if n > 0
                    app.procesarTexto(char(read(app.puerto, n, "char")));
                end
                if toc(app.tGrafica) >= app.PERIODO_GRAFICA
                    app.tGrafica = tic;
                    app.dibujar();
                end
                if toc(app.tDatos) > 1
                    app.lblMedidas.Text = 'SIN DATOS del ESP32';
                end
                drawnow limitrate
            catch err
                app.desconectar();   % sin latidos el ESP32 apaga el motor por sí solo
                app.mensaje(['Error de comunicación: ' err.message]);
            end
        end

        function procesarTexto(app, texto)
            texto = [app.resto texto];
            cortes = find(texto == newline);
            if isempty(cortes)
                app.resto = texto;
                return
            end
            app.resto = texto(cortes(end) + 1:end);
            lineas = strsplit(texto(1:cortes(end) - 1), newline);
            datos = zeros(numel(lineas), 6);
            reg = zeros(numel(lineas), 11);
            nd = 0;
            nr = 0;
            for i = 1:numel(lineas)
                l = strtrim(lineas{i});
                if startsWith(l, 'D,')
                    v = sscanf(l(3:end), '%f,%f,%f,%f,%f,%f');
                    if numel(v) ~= 6
                        continue
                    end
                    v = v.';
                    v(1) = v(1) / 1000;                  % ms -> s
                    nd = nd + 1;
                    datos(nd, :) = v;
                    enMarcha = v(2) == 1 || v(2) == 2 || v(2) == 4;
                    if enMarcha && ~app.grabando         % empieza una prueba nueva
                        app.grabando = true;
                        app.verEnVivo();
                        app.nRegistro = 0;
                        nr = 0;
                        app.registro = zeros(20000, 11);
                        app.juegoPrueba = app.listaJuegos.Value;
                        app.pruebaSinExportar = true;
                    end
                    if app.grabando
                        nr = nr + 1;
                        reg(nr, :) = [v app.gananciasEsp];
                        if ~enMarcha                      % primera muestra tras detenerse
                            app.anexarRegistro(reg(1:nr, :));
                            nr = 0;
                            app.grabando = false;
                            app.habilitarControles();
                            app.mostrarPrueba();          % la prueba completa aparece al lado
                        end
                    end
                elseif startsWith(l, 'S,')
                    v = sscanf(l(3:end), '%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f');
                    if numel(v) >= 10        % 11 con swing-up, 12 con energía, 14 con recuperación
                        app.recibirEstado(v.');
                    end
                elseif startsWith(l, 'E,')
                    app.mensaje(['ESP32: ' l(3:end)]);
                elseif startsWith(l, 'FURUTA,')
                    app.grabando = false;
                    app.mensaje(['El ESP32 se reinició. Deja el péndulo colgando quieto y pulsa ' ...
                        '"Colgando aquí".']);
                    app.enviar('?');
                end
            end
            if nr > 0
                app.anexarRegistro(reg(1:nr, :));
            end
            if nd > 0
                app.tDatos = tic;
                app.hayDatosNuevos = true;
                app.historia = [app.historia; datos(1:nd, :)];
                tFin = app.historia(end, 1);
                % Conservar solo la ventana visible (y descartar tiempos de antes de un reinicio)
                visible = app.historia(:, 1) >= tFin - app.VENTANA & app.historia(:, 1) <= tFin;
                app.historia = app.historia(visible, :);
            end
        end

        function anexarRegistro(app, filas)
            n = size(filas, 1);
            while app.nRegistro + n > size(app.registro, 1)
                app.registro = [app.registro; zeros(20000, 11)];
            end
            app.registro(app.nRegistro + (1:n), :) = filas;
            app.nRegistro = app.nRegistro + n;
        end

        function recibirEstado(app, v)
            % v = [estado falla kp ki kd kbp kbv invEnc invMot sobretiempos fuerza energia]
            cambio = v(1) ~= app.estado;
            terminoMedicion = app.estado == 5 && v(1) ~= 5;
            app.estado = v(1);
            if numel(v) >= 12
                app.energiaEsp = v(12);
                app.lblEnergia.Text = sprintf('ESP32: %.1f', v(12));
                app.lblEnergia.Tooltip = sprintf('A en el ESP32 = %.1f (periodo colgando %.3f s)', ...
                    v(12), 2 * pi / sqrt(v(12)));
                if ~app.energiaSincronizada || (terminoMedicion && v(2) == 0)
                    app.energiaSincronizada = true;
                    app.campoEnergia.Value = min(max(v(12), 20), 400);
                end
                if terminoMedicion && v(2) == 0
                    app.mensaje(sprintf(['Periodo medido: T = %.3f s  ->  A = %.1f (guardado en el ESP32). ' ...
                        'Ahora pulsa "Escalar ganancias" y guarda el juego de esta masa.'], ...
                        2 * pi / sqrt(v(12)), v(12)));
                end
            else
                app.lblEnergia.Text = 'ESP32: firmware viejo';
            end
            if numel(v) >= 14
                if v(14) > app.recuperacionesEsp && v(1) == 4
                    app.mensaje(sprintf(['Se cayó (recuperación #%d): lo calma abajo y lo vuelve a subir. ' ...
                        'PARO o Esc para detener.'], v(14)));
                end
                app.recuperacionesEsp = v(14);
                % Si el ESP32 se reinició o no recibió la orden, volver a mandarla
                if (v(13) ~= 0) ~= app.chkRecuperar.Value && ~isempty(app.puerto)
                    app.enviarRecuperar();
                end
            end
            app.gananciasEsp = v(3:7);
            for k = 1:5
                app.lblEsp{k}.Text = sprintf('%.6g', v(k + 2));
            end
            texto = app.ESTADOS{v(1) + 1};
            if v(1) == 0 && v(2) > 0
                texto = app.FALLAS{v(2) + 1};
            end
            if v(10) > 0
                texto = sprintf('%s  (ciclos atrasados: %d)', texto, v(10));
            end
            app.lblEstado.Text = texto;
            app.chkInvEncoder.Value = v(8) ~= 0;
            app.chkInvMotor.Value = v(9) ~= 0;
            if cambio
                app.habilitarControles();
            end
        end

        function dibujar(app)
            if app.revisando || ~app.hayDatosNuevos || isempty(app.historia)
                return
            end
            app.hayDatosNuevos = false;
            h = app.historia;
            t = h(:, 1) - h(end, 1);
            columnas = [3 4 5];
            for k = 1:3
                set(app.curvas(k), 'XData', t, 'YData', h(:, columnas(k)));
            end
            % Ampliar el eje del péndulo cuando está lejos de la vertical
            m = max(abs(h(:, 3)));
            if m > 30
                ylim(app.ejes(1), [-190 190]);
            else
                ylim(app.ejes(1), [-30 30]);
            end
            app.lblMedidas.Text = sprintf('Péndulo: %7.2f°     Brazo: %7.1f°     u: %6.0f °/s²', ...
                h(end, 3), h(end, 4), h(end, 5));
        end
    end

    %% Órdenes y ganancias
    methods (Access = private)
        function iniciar(app)
            % La prueba anterior se guarda sola para no perderla (el motor está apagado)
            if app.pruebaSinExportar && app.nRegistro > 0
                app.exportar();
            end
            % Primero las ganancias en pantalla, para que lo que se ve sea lo que corre. La fuerza y A
            % también, por si se cae y la recuperación lo vuelve a subir.
            if app.enviarGanancias() && app.cambiarFuerza() && app.enviarEnergia(false) && app.enviarRecuperar()
                app.enviar('R');
                texto = 'Armado. El brazo actual es el centro. Acerca el péndulo a la vertical y suéltalo.';
                if app.chkRecuperar.Value
                    texto = [texto ' OJO: si se cae, el brazo empezará el swing-up solo.'];
                end
                app.mensaje(texto);
            end
        end

        function levantar(app)
            if app.campoValor{1}.Value <= 0
                app.mensaje('Pon o carga las ganancias del PID (Kp > 0): atrapan el péndulo arriba.');
                return
            end
            if app.pruebaSinExportar && app.nRegistro > 0
                app.exportar();
            end
            if app.enviarGanancias() && app.cambiarFuerza() && app.enviarEnergia(false) && app.enviarRecuperar() ...
                    && app.enviar('L')
                app.mensaje(['Swing-up: el brazo se moverá rápido y su posición actual es el centro. ' ...
                    'PARO o Esc para apagar.']);
            end
        end

        function ok = cambiarFuerza(app)
            ok = false;
            if ~isempty(app.puerto)
                ok = app.enviar(sprintf('F %.0f', app.campoFuerza.Value));
            end
        end

        function ok = enviarEnergia(app, avisar)
            % A = g / longitud equivalente del péndulo [1/s²]; el ESP32 la guarda
            if isnan(app.energiaEsp)
                % Firmware sin energía ajustable: no bloquear el swing-up
                ok = ~avisar;
                if avisar
                    app.mensaje('Este firmware no admite A: sube el firmware nuevo.');
                end
                return
            end
            ok = app.enviar(sprintf('A %.4g', app.campoEnergia.Value));
            if ok && avisar
                app.mensaje(sprintf('A = %.1f enviada (periodo equivalente %.3f s).', ...
                    app.campoEnergia.Value, 2 * pi / sqrt(app.campoEnergia.Value)));
            end
        end

        function cambiarRecuperar(app)
            setpref('FurutaApp', 'recuperar', app.chkRecuperar.Value);   % se recuerda al cerrar la app
            if ~isempty(app.puerto)
                app.enviarRecuperar();
            end
            if app.chkRecuperar.Value
                app.mensaje(['Recuperación activada: si se cae equilibrando, lo calma abajo y lo vuelve a subir. ' ...
                    'Solo se detiene con PARO / Esc, el límite del brazo o si no lo atrapa en 30 s.']);
            else
                app.mensaje('Recuperación desactivada: si se cae, se apaga.');
            end
        end

        function ok = enviarRecuperar(app)
            ok = true;
            if ~isempty(app.puerto)
                ok = app.enviar(sprintf('V %d', app.chkRecuperar.Value));
            end
        end

        function escalarGanancias(app)
            % Mismo péndulo "a otra escala de tiempo": con alfa'' = A·sin(alfa) - (r/g)·A·cos(alfa)·u,
            % el lazo cerrado se conserva si Kp no cambia, Kd y Ki van con 1/sqrt(A) y sqrt(A),
            % Kbp con A y Kbv con sqrt(A). Base: el juego "0g" (o 282/0/25/4/4 con A = 91).
            base = [282 0 25 4 4];
            aBase = 91;
            origen = 'valores de fábrica';
            try
                juegos = app.leerJuegos();
                i = find(strcmp({juegos.nombre}, '0g'), 1);
                if ~isempty(i)
                    base = juegos(i).valores;
                    origen = 'juego "0g"';
                    if juegos(i).energia >= 20 && juegos(i).energia <= 400
                        aBase = juegos(i).energia;
                    end
                end
            catch err
                app.mensaje(['No se pudo leer juegos_ganancias.json: ' err.message]);
                return
            end
            a = app.campoEnergia.Value;
            r = a / aBase;
            nuevo = [base(1), base(2) * sqrt(r), base(3) / sqrt(r), base(4) * r, base(5) * sqrt(r)];
            nuevo = round(nuevo .* [1 100 10 100 100]) ./ [1 100 10 100 100];
            for k = 1:5
                lim = app.deslizador{k}.Limits;
                if nuevo(k) > lim(2)
                    lim(2) = ceil(nuevo(k) * 1.5);
                end
                app.ponerRango(k, lim, nuevo(k));
            end
            app.marcarCambio();
            app.mensaje(sprintf(['Ganancias escaladas desde el %s (A = %.1f) a A = %.1f: Kp %g, Ki %g, Kd %g, ' ...
                'Kbp %g, Kbv %g. INICIAR y SWING-UP las envían; guarda el juego con el nombre de esta masa.'], ...
                origen, aBase, a, nuevo));
        end

        function medirPeriodo(app)
            if app.enviar('P')
                app.mensaje(['Midiendo: el motor sostiene el brazo quieto. Separa el péndulo 15-30° de ' ...
                    'la posición colgando y suéltalo sin tocar el brazo. Tarda unos 5 s. PARO o Esc para cancelar.']);
            end
        end

        function paro(app)
            app.pendienteEnvio = false;
            if ~isempty(app.puerto)
                if app.enviar('X')
                    app.mensaje('PARO enviado.');
                end
            end
        end

        function tecla(app, ev)
            if strcmp(ev.Key, 'escape')
                app.paro();
            end
        end

        function v = valores(app)
            v = zeros(1, 5);
            for k = 1:5
                v(k) = app.campoValor{k}.Value;
            end
        end

        function ok = enviarGanancias(app)
            ok = app.enviar(sprintf('G %.6g %.6g %.6g %.6g %.6g', app.valores()));
        end

        function aplicar(app)
            if app.enviarGanancias()
                app.mensaje('Ganancias enviadas. La columna "En ESP32" muestra las que están activas.');
            end
        end

        function cambiarVivo(app)
            app.pendienteEnvio = app.chkVivo.Value && ~isempty(app.puerto);
        end

        function marcarCambio(app)
            % En vivo se envía en el siguiente ciclo del timer (máximo ~20 envíos por segundo)
            if app.chkVivo.Value && ~isempty(app.puerto)
                app.pendienteEnvio = true;
            end
        end

        function moverDeslizador(app, k, valor)
            lim = app.deslizador{k}.Limits;
            % Redondear a 1/1000 del rango para que los números sean legibles
            paso = 10 ^ floor(log10((lim(2) - lim(1)) / 1000));
            valor = min(max(round(valor / paso) * paso, lim(1)), lim(2));
            app.campoValor{k}.Value = valor;
            app.marcarCambio();
        end

        function escribirValor(app, k, valor)
            app.deslizador{k}.Value = valor;
            app.marcarCambio();
        end

        function cambiarRango(app, k, ev)
            lim = [app.campoMin{k}.Value, app.campoMax{k}.Value];
            valor = app.campoValor{k}.Value;
            negativoNoValido = k <= 3 && lim(1) < 0;
            if lim(1) >= lim(2) || valor < lim(1) || valor > lim(2) || negativoNoValido
                casilla = ev.Source;
                casilla.Value = ev.PreviousValue;
                app.mensaje(['Rango no válido: Mín < Máx, debe contener el valor actual y Kp, Ki, Kd ' ...
                    'no pueden ser negativos.']);
                return
            end
            app.ponerRango(k, lim, valor);
        end

        function ponerRango(app, k, lim, valor)
            % Ampliar primero para que el valor nunca quede fuera durante el cambio
            app.campoValor{k}.Limits = [-Inf Inf];
            app.campoValor{k}.Value = valor;
            app.campoValor{k}.Limits = lim;
            actual = app.deslizador{k}.Limits;
            app.deslizador{k}.Limits = [min([actual(1) lim(1) valor]), max([actual(2) lim(2) valor])];
            app.deslizador{k}.Value = valor;
            app.deslizador{k}.Limits = lim;
            app.campoMin{k}.Value = lim(1);
            app.campoMax{k}.Value = lim(2);
        end

        function habilitarControles(app)
            conectado = ~isempty(app.puerto);
            reposo = conectado && app.estado == 0;
            app.listaPuertos.Enable = ~conectado;
            app.btnActualizar.Enable = ~conectado;
            app.btnIniciar.Enable = reposo;
            app.btnLevantar.Enable = reposo;
            app.btnAplicar.Enable = conectado;
            app.btnColgando.Enable = reposo;
            app.btnVertical.Enable = reposo;
            app.btnPrueba.Enable = reposo;
            app.btnMedir.Enable = reposo;
            app.btnEnergia.Enable = reposo;
            app.btnEscalar.Enable = true;
            app.chkInvEncoder.Enable = reposo;
            app.chkInvMotor.Enable = reposo;
            % Exportar solo con el motor apagado: escribir el archivo detiene el latido un momento
            app.btnExportar.Enable = app.nRegistro > 0 && ~app.grabando && app.estado == 0;
        end

        function mensaje(app, texto)
            if ~isempty(app.fig) && isvalid(app.fig)
                app.lblMensaje.Text = texto;
            end
        end
    end

    %% Juegos de ganancias y CSV
    methods (Access = private)
        function archivo = archivoJuegos(app)
            archivo = fullfile(app.carpeta, 'juegos_ganancias.json');
        end

        function juegos = leerJuegos(app)
            juegos = struct('nombre', {}, 'valores', {}, 'rangos', {}, 'energia', {});
            if ~isfile(app.archivoJuegos())
                return
            end
            leido = jsondecode(fileread(app.archivoJuegos()));
            for i = 1:numel(leido)
                if iscell(leido)          % juegos con y sin energía en el mismo archivo
                    e = leido{i};
                else
                    e = leido(i);
                end
                juegos(i).nombre = e.nombre;
                juegos(i).valores = reshape(e.valores, 1, 5);
                juegos(i).rangos = reshape(e.rangos, 5, 2);
                juegos(i).energia = NaN;  % juegos guardados antes de existir A
                if isfield(e, 'energia') && isnumeric(e.energia) && isscalar(e.energia)
                    juegos(i).energia = e.energia;
                end
            end
        end

        function cargarListaJuegos(app)
            try
                juegos = app.leerJuegos();
                actual = app.listaJuegos.Value;
                app.listaJuegos.Items = unique([{'0g', '50g', '100g'}, {juegos.nombre}], 'stable');
                app.listaJuegos.Value = actual;
            catch err
                app.mensaje(['No se pudo leer juegos_ganancias.json: ' err.message]);
            end
        end

        % No usa ventanas de diálogo para poder guardar y cargar con el péndulo en marcha
        function guardarJuego(app)
            nombre = strtrim(app.listaJuegos.Value);
            if isempty(nombre)
                app.mensaje('Escribe un nombre para el juego (por ejemplo 50g).');
                return
            end
            try
                juegos = app.leerJuegos();
                i = find(strcmp({juegos.nombre}, nombre), 1);
                existia = ~isempty(i);
                if ~existia
                    i = numel(juegos) + 1;
                end
                rangos = zeros(5, 2);
                for k = 1:5
                    rangos(k, :) = app.deslizador{k}.Limits;
                end
                juegos(i).nombre = nombre;
                juegos(i).valores = app.valores();
                juegos(i).rangos = rangos;
                juegos(i).energia = app.campoEnergia.Value;
                for j = 1:numel(juegos)   % JSON no admite NaN: 0 = sin energía guardada
                    if ~(juegos(j).energia > 0)
                        juegos(j).energia = 0;
                    end
                end
                f = fopen(app.archivoJuegos(), 'w', 'n', 'UTF-8');
                if f < 0
                    error('FurutaApp:archivo', 'No se puede escribir el archivo.');
                end
                fprintf(f, '%s', jsonencode(juegos, 'PrettyPrint', true));
                fclose(f);
                app.listaJuegos.Value = nombre;
                app.cargarListaJuegos();
                if existia
                    app.mensaje(['Juego "' nombre '" sobrescrito.']);
                else
                    app.mensaje(['Juego "' nombre '" guardado.']);
                end
            catch err
                app.mensaje(['No se pudo guardar: ' err.message]);
            end
        end

        function cargarJuego(app)
            nombre = strtrim(app.listaJuegos.Value);
            try
                juegos = app.leerJuegos();
                i = find(strcmp({juegos.nombre}, nombre), 1);
                if isempty(i)
                    app.mensaje(['No hay un juego guardado con el nombre "' nombre '".']);
                    return
                end
                for k = 1:5
                    app.ponerRango(k, juegos(i).rangos(k, :), juegos(i).valores(k));
                end
                textoA = '';
                a = juegos(i).energia;
                if a >= 20 && a <= 400
                    app.campoEnergia.Value = a;
                    textoA = sprintf(' A = %.1f (se envía al pulsar SWING-UP).', a);
                end
                app.marcarCambio();
                if app.chkVivo.Value
                    app.mensaje(['Juego "' nombre '" cargado y enviado.' textoA]);
                else
                    app.mensaje(['Juego "' nombre '" cargado. Pulsa Aplicar para enviarlo.' textoA]);
                end
            catch err
                app.mensaje(['No se pudo cargar: ' err.message]);
            end
        end

        function exportar(app)
            if app.nRegistro == 0
                app.mensaje('Todavía no hay ninguna prueba grabada.');
                return
            end
            try
                destino = fullfile(app.carpeta, 'datos');
                if ~isfolder(destino)
                    mkdir(destino);
                end
                r = app.registro(1:app.nRegistro, :);
                r(:, 1) = r(:, 1) - r(1, 1);
                T = array2table(r, 'VariableNames', {'t_s', 'estado', 'pendulo_deg', 'brazo_deg', ...
                    'u_deg_s2', 'vel_brazo_deg_s', 'kp', 'ki', 'kd', 'kbrazo_pos', 'kbrazo_vel'});
                limpio = regexprep(app.juegoPrueba, '[^a-zA-Z0-9_\-]', '_');
                sello = char(datetime('now', 'Format', 'yyyyMMdd_HHmmss'));
                archivo = fullfile(destino, ['prueba_' sello '_' limpio '.csv']);
                writetable(T, archivo);
                app.pruebaSinExportar = false;
                png = strrep(archivo, '.csv', '.png');
                app.graficarPrueba(r, png);
                app.mensaje(sprintf('Exportadas %d muestras a %s (y la gráfica en .png)', app.nRegistro, archivo));
            catch err
                app.mensaje(['No se pudo exportar: ' err.message]);
            end
        end
        function alternarVista(app)
            if app.revisando
                app.verEnVivo();
            else
                app.mostrarPrueba();
            end
        end

        function verEnVivo(app)
            app.revisando = false;
            delete(app.marcas(isgraphics(app.marcas)));
            app.marcas = gobjects(0);
            for k = 1:3
                xlim(app.ejes(k), [-app.VENTANA 0]);
                ylim(app.ejes(k), 'auto');
            end
            ylim(app.ejes(1), [-30 30]);
            app.hayDatosNuevos = true;
            app.lblResumen.Text = 'EN VIVO (últimos 10 s)';
            app.btnVista.Text = 'Ver última prueba';
        end

        function mostrarPrueba(app)
            % Dibuja la última prueba COMPLETA en las gráficas de la ventana, con ganancias y métricas
            if app.nRegistro == 0
                app.mensaje('Todavía no hay ninguna prueba grabada.');
                return
            end
            r = app.registro(1:app.nRegistro, :);
            r(:, 1) = r(:, 1) - r(1, 1);
            app.revisando = true;
            delete(app.marcas(isgraphics(app.marcas)));
            app.marcas = gobjects(0);
            t = r(:, 1);
            columnas = [3 4 5];
            cambios = find(any(diff(r(:, 7:11)) ~= 0, 2)) + 1;
            for k = 1:3
                set(app.curvas(k), 'XData', t, 'YData', r(:, columnas(k)));
                xlim(app.ejes(k), [0 max(t(end), 1e-3)]);
                ylim(app.ejes(k), 'auto');
                for c = cambios.'
                    app.marcas(end + 1) = xline(app.ejes(k), t(c), 'm-', ...
                        sprintf('Kp=%g Ki=%g Kd=%g', r(c, 7), r(c, 8), r(c, 9)), ...
                        'LabelOrientation', 'horizontal', 'FontSize', 8);
                end
            end
            if max(abs(r(:, 3))) <= 30
                ylim(app.ejes(1), [-30 30]);
            end
            [ganancias, metricas] = FurutaApp.resumen(r);
            app.lblResumen.Text = sprintf('ÚLTIMA PRUEBA (%.1f s)  %s\n%s', t(end), ganancias, metricas);
            app.btnVista.Text = 'Ver en vivo';
        end

        function capturar(app)
            % Captura de la ventana completa tal como se ve (gráficas en vivo incluidas)
            try
                destino = fullfile(app.carpeta, 'capturas');
                if ~isfolder(destino)
                    mkdir(destino);
                end
                sello = char(datetime('now', 'Format', 'yyyyMMdd_HHmmss'));
                v = app.valores();
                archivo = fullfile(destino, sprintf('captura_%s_Kp%g_Ki%g_Kd%g.png', sello, v(1), v(2), v(3)));
                exportapp(app.fig, archivo);
                app.mensaje(['Captura guardada en ' archivo]);
            catch err
                app.mensaje(['No se pudo capturar: ' err.message]);
            end
        end

        function graficarPrueba(~, r, archivo)
            % Gráfica de la prueba COMPLETA (no solo los últimos 10 s) con ganancias y métricas,
            % para decidir qué cambiar en Kp, Ki, Kd.
            % r = [t estado alfa brazo u vel kp ki kd kbp kbv]
            f = figure('Visible', 'off', 'Position', [100 100 1100 850], 'Color', 'w');
            limpiar = onCleanup(@() close(f));
            t = r(:, 1);
            eq = r(:, 2) == 2;                     % muestras equilibrando
            tl = tiledlayout(f, 3, 1, 'TileSpacing', 'compact');

            % Instantes en que cambiaron las ganancias
            cambios = find(any(diff(r(:, 7:11)) ~= 0, 2)) + 1;

            datos = {r(:, 3), r(:, 4), r(:, 5)};
            titulos = {'Ángulo del péndulo (0 = arriba)', 'Posición del brazo', 'Salida de control u'};
            unidades = {'grados', 'grados', 'grados/s²'};
            for k = 1:3
                ax = nexttile(tl);
                plot(ax, t, datos{k}, 'LineWidth', 1.1);
                hold(ax, 'on'); grid(ax, 'on');
                if k == 1
                    yline(ax, [-20 20], 'r--');
                    yline(ax, 0, 'k:');
                end
                for c = cambios.'
                    xline(ax, t(c), 'm-', sprintf('Kp=%g Ki=%g Kd=%g', r(c, 7), r(c, 8), r(c, 9)), ...
                        'LabelOrientation', 'horizontal', 'FontSize', 7);
                end
                title(ax, titulos{k}); ylabel(ax, unidades{k});
                xlim(ax, [t(1) max(t(end), t(1) + 1e-3)]);
            end
            xlabel(ax, 'tiempo (s)');

            [ganancias, metricas] = FurutaApp.resumen(r);
            title(tl, {ganancias, metricas}, 'FontSize', 10);
            exportgraphics(f, archivo, 'Resolution', 150);
        end
    end

    methods (Static, Access = private)
        function [ganancias, metricas] = resumen(r)
            % r = [t estado alfa brazo u vel kp ki kd kbp kbv]
            g0 = r(1, 7:11); g1 = r(end, 7:11);
            if isequal(g0, g1)
                ganancias = sprintf('Kp=%g  Ki=%g  Kd=%g  Kbp=%g  Kbv=%g', g0);
            else
                ganancias = sprintf('Inicio: Kp=%g Ki=%g Kd=%g Kbp=%g Kbv=%g  →  Final: Kp=%g Ki=%g Kd=%g Kbp=%g Kbv=%g', g0, g1);
            end
            eq = r(:, 2) == 2;
            if ~any(eq)
                metricas = 'No hubo muestras en estado EQUILIBRANDO.';
                return
            end
            t = r(eq, 1); a = r(eq, 3); b = r(eq, 4); u = r(eq, 5);
            dur = t(end) - t(1);
            cruces = sum(abs(diff(sign(a - mean(a)))) > 0);
            frec = NaN;
            if dur > 0
                frec = cruces / (2 * dur);
            end
            metricas = sprintf(['Equilibrio %.1f s | péndulo RMS %.2f°, máx %.2f°, media %.2f° | ' ...
                'oscilación ~%.1f Hz | brazo rango %.0f° | u RMS %.0f, máx %.0f'], ...
                dur, rms(a), max(abs(a)), mean(a), frec, max(b) - min(b), rms(u), max(abs(u)));
        end
    end
end
