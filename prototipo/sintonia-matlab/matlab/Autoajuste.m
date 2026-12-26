classdef Autoajuste < handle
    % AUTOAJUSTE  Ajuste automático de las ganancias probando sobre el péndulo real.
    %
    % Búsqueda por coordenadas ("twiddle"): sube y baja una ganancia cada vez y conserva
    % el cambio si la prueba sale mejor.
    %   - Si el péndulo se cae, la prueba se califica por el tiempo que aguantó. El usuario
    %     pulsa INICIAR para la siguiente.
    %   - Si aguanta T_ASENTAR + T_MEDIR segundos, se califica por lo quieto que estuvo y
    %     la siguiente candidata se aplica sin detener el lazo.
    % Las ganancias no salen de los límites dados (los Mín y Máx de la ventana).
    %
    % Esta clase no usa la interfaz ni el puerto serie: solo recibe muestras.

    properties (Constant)
        T_ASENTAR = 0.5;        % [s] se ignora tras cambiar las ganancias
        T_MEDIR = 3.0;          % [s] ventana que se califica
        ANGULO_ABORTO = 12;     % [°] vuelve a las mejores antes del corte de 20°
        PASO_RELATIVO = 0.25;
        PASO_MINIMO = [30 20 4 0.5 0.5];   % [Kp Ki Kd Kbp Kbv]
        CRECER = 1.3;
        ENCOGER = 0.6;
    end

    properties (SetAccess = private)
        mejores                 % [Kp Ki Kd Kbp Kbv]
        costoMejor = Inf
        aguanteMejor = 0        % [s]
        sostiene = false        % las mejores ya aguantan una ventana completa
        candidata
        pruebas = 0
        terminado = false
        resumen = ''
    end

    properties (Access = private)
        limites                 % 5x2
        paso
        indice = 0              % posición en la lista de ganancias activas (0 = medir la base)
        direccion = 1
        enPrueba = false
        tInicio = 0
        suma = [0 0 0]          % acumulados de ángulo², brazo², u²
        n = 0
        alfaPrevio = 0
        brazoPrevio = 0
    end

    methods
        function obj = Autoajuste(ganancias, limites)
            ganancias = reshape(ganancias, 1, 5);
            if ganancias(1) <= 0
                error('Autoajuste:sinPartida', 'Pon un Kp mayor que 0 como punto de partida.');
            end
            obj.limites = limites;
            obj.mejores = min(max(ganancias, limites(:, 1).'), limites(:, 2).');
            obj.candidata = obj.mejores;
            obj.paso = max(obj.PASO_RELATIVO * obj.mejores, obj.PASO_MINIMO);
        end

        function cambio = muestra(obj, t, estado, alfa, brazo, u)
            % Procesa una muestra. Devuelve true si cambió la candidata (hay que enviarla).
            cambio = false;
            if obj.terminado
                return
            end
            if estado == 2
                if ~obj.enPrueba || t < obj.tInicio
                    obj.empezar(t);
                end
                obj.alfaPrevio = alfa;
                obj.brazoPrevio = brazo;
                transcurrido = t - obj.tInicio;
                if obj.sostiene && abs(alfa) > obj.ANGULO_ABORTO && ~isequal(obj.candidata, obj.mejores)
                    cambio = obj.calificarFallo(transcurrido);
                    obj.enPrueba = false;      % la siguiente muestra empieza otra prueba
                    return
                end
                if transcurrido > obj.T_ASENTAR
                    obj.suma = obj.suma + [alfa^2, brazo^2, u^2];
                    obj.n = obj.n + 1;
                end
                if transcurrido >= obj.T_ASENTAR + obj.T_MEDIR
                    cambio = obj.calificarExito(transcurrido);
                    obj.enPrueba = false;
                end
            elseif obj.enPrueba
                % Se detuvo en mitad de una prueba. Cuenta como fallo si el péndulo cayó o el
                % brazo llegó al límite; un PARO manual o una desconexión no cuentan.
                obj.enPrueba = false;
                cayo = abs(alfa) > 18 || abs(obj.alfaPrevio) > 18;
                limite = abs(brazo) > 175 || abs(obj.brazoPrevio) > 175;
                if cayo || limite
                    cambio = obj.calificarFallo(t - obj.tInicio);
                end
            end
        end
    end

    methods (Access = private)
        function empezar(obj, t)
            obj.enPrueba = true;
            obj.tInicio = t;
            obj.suma = [0 0 0];
            obj.n = 0;
        end

        function cambio = calificarExito(obj, aguante)
            m = obj.suma / max(obj.n, 1);
            % Menor es mejor: péndulo quieto, brazo cerca del centro y poco esfuerzo
            costo = m(1) + m(2) / 30^2 + m(3) / 1000^2;
            obj.pruebas = obj.pruebas + 1;
            obj.resumen = sprintf('prueba %d: se sostuvo, costo %.2f', obj.pruebas, costo);
            if obj.indice == 0              % medición de la base
                obj.costoMejor = costo;
                obj.mejores = obj.candidata;
                obj.sostiene = true;
                obj.aguanteMejor = aguante;
                cambio = obj.avanzar();
            elseif ~obj.sostiene || costo < 0.95 * obj.costoMejor
                primera = ~obj.sostiene;
                obj.aceptar(costo, aguante);
                obj.sostiene = true;
                if primera
                    obj.indice = 0;         % ahora también se ajustan las ganancias del brazo
                    cambio = obj.avanzar();
                else
                    cambio = obj.siguienteGanancia();
                end
            else
                cambio = obj.rechazar();
            end
        end

        function cambio = calificarFallo(obj, aguante)
            obj.pruebas = obj.pruebas + 1;
            obj.resumen = sprintf('prueba %d: falló a los %.2f s', obj.pruebas, aguante);
            if obj.indice == 0
                % La base no se sostiene: queda como referencia de tiempo
                obj.sostiene = false;
                obj.costoMejor = Inf;
                obj.aguanteMejor = aguante;
                cambio = obj.avanzar();
            elseif ~obj.sostiene && aguante > 1.1 * obj.aguanteMejor
                obj.aceptar(Inf, aguante);
                cambio = obj.siguienteGanancia();
            else
                cambio = obj.rechazar();
            end
        end

        function aceptar(obj, costo, aguante)
            i = obj.activas();
            i = i(obj.indice);
            obj.mejores = obj.candidata;
            obj.costoMejor = costo;
            obj.aguanteMejor = aguante;
            obj.paso(i) = obj.paso(i) * obj.CRECER;
        end

        function cambio = rechazar(obj)
            if obj.direccion > 0
                obj.direccion = -1;
                cambio = obj.proponer();
            else
                % Solo se afina el paso cuando ya hay algo que se sostiene
                if obj.sostiene
                    i = obj.activas();
                    i = i(obj.indice);
                    obj.paso(i) = obj.paso(i) * obj.ENCOGER;
                end
                cambio = obj.siguienteGanancia();
            end
        end

        function lista = activas(obj)
            if ~obj.sostiene
                lista = [1 3];                      % Kp y Kd hasta que se sostenga
            elseif obj.mejores(2) > 0
                lista = [1 3 4 5 2];
            else
                lista = [1 3 4 5];                  % Ki solo si el usuario empezó con él
            end
        end

        function cambio = siguienteGanancia(obj)
            lista = obj.activas();
            if obj.indice >= numel(lista)
                % Fin de ronda
                pequenos = obj.sostiene && all(obj.paso(lista) < 0.2 * obj.PASO_MINIMO(lista));
                if pequenos
                    obj.terminado = true;
                    cambio = ~isequal(obj.candidata, obj.mejores);
                    obj.candidata = obj.mejores;
                    return
                end
                if obj.sostiene
                    % Volver a medir las mejores: las mediciones reales tienen ruido
                    obj.indice = 0;
                    cambio = ~isequal(obj.candidata, obj.mejores);
                    obj.candidata = obj.mejores;
                    return
                end
                obj.indice = 0;
            end
            cambio = obj.avanzar();
        end

        function cambio = avanzar(obj)
            obj.indice = obj.indice + 1;
            obj.direccion = 1;
            cambio = obj.proponer();
        end

        function cambio = proponer(obj)
            lista = obj.activas();
            i = lista(obj.indice);
            nueva = obj.mejores;
            nueva(i) = min(max(nueva(i) + obj.direccion * obj.paso(i), obj.limites(i, 1)), ...
                obj.limites(i, 2));
            nueva(i) = round(nueva(i), 3);
            if isequal(nueva, obj.mejores)          % está en el límite: no hay nada que probar
                cambio = obj.rechazar();
                return
            end
            cambio = ~isequal(nueva, obj.candidata);
            obj.candidata = nueva;
        end
    end
end
