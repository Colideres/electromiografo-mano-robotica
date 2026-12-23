function datos = emg_adquirir(puerto, duracion)
% Captura la senal EMG que manda la Nucleo por el USB.
%
% Uso:   datos = emg_adquirir("COM3", 10)     % 10 segundos por el COM3
%        datos = emg_adquirir                 % busca el puerto solo y graba 10 s
%
% Como funciona: la placa muestrea a 2 kHz y normalmente manda texto. Cuando le
% enviamos una 'B' cambia a modo binario y empieza a mandar una trama de 9 bytes
% por cada muestra:
%       0xA5 0x5A | cruda (2 bytes) | MAV x16 (2 bytes) | A0 (2 bytes) | mano (1 byte)
% Los dos primeros bytes (A5 5A) son la cabecera, los usamos para saber donde
% empieza cada trama. Al terminar le mandamos una 'T' para que vuelva a texto.
%
% Devuelve una estructura con todo ya convertido a voltios:
%       t      tiempo en segundos
%       cruda  EMG cruda del pin A1 (viene montada sobre 1.65 V)
%       mav    media movil que calcula la Nucleo en tiempo real
%       a0     envolvente analogica del circuito (pin A0)
%       mano   0 = abierta, 1 = cerrada
%       fs     frecuencia de muestreo
%
% Ojo: el puerto solo lo puede usar un programa a la vez, asi que hay que cerrar
% el monitor serie del Arduino IDE o cualquier otro terminal antes de correr esto.
%
% Control 2 - UNP - Silva Reyes William / Valdiviezo Anton Jery

    if nargin < 1 || strlength(string(puerto)) == 0
        % si no nos dicen el puerto usamos el primero que este libre
        libres = serialportlist("available");
        if isempty(libres)
            error(['No aparece ningun puerto serie. Revisa que la Nucleo este conectada por USB ' ...
                   'y que no haya otro programa usando el puerto.']);
        end
        puerto = libres(end);
    end
    if nargin < 2, duracion = 10;   end

    FS = 2000;              % la misma frecuencia de muestreo que pusimos en el firmware
    NB = 9;                 % bytes por trama
    K  = 3.3 / 4095;        % para pasar de cuentas del ADC (12 bits) a voltios

    fprintf('Abriendo %s a 921600 baudios...\n', puerto);
    s = serialport(puerto, 921600, "Timeout", 2);
    % esto asegura que la placa vuelva a modo texto aunque cortemos con Ctrl+C
    limpiar = onCleanup(@() cerrar(s));

    flush(s);
    write(s, 'B', "char");      % le pedimos el modo binario
    pause(0.3);
    flush(s);                    % botamos lo que haya quedado de texto en el buffer

    fprintf('Capturando %g s... (relaja y contrae el musculo varias veces)\n', duracion);
    nBytes = (duracion * FS + 2) * NB;
    buf = zeros(1, nBytes, 'uint8');  n = 0;  t0 = tic;
    while n < nBytes && toc(t0) < duracion + 5
        k = s.NumBytesAvailable;
        if k > 0
            k = min(k, nBytes - n);
            buf(n+1:n+k) = read(s, k, "uint8");
            n = n + k;
        else
            pause(0.005);
        end
    end
    buf = buf(1:n);
    clear limpiar                % aqui se cierra el puerto

    % Buscamos donde empieza la primera trama completa. Para no confundirnos con un
    % A5 5A que aparezca de casualidad dentro de los datos, exigimos que 9 bytes
    % despues haya otra cabecera.
    i0 = 0;
    for i = 1:min(numel(buf) - NB - 1, 200)
        if buf(i) == 165 && buf(i+1) == 90 && buf(i+NB) == 165 && buf(i+NB+1) == 90
            i0 = i;  break
        end
    end
    if i0 == 0
        error('No se encontraron tramas validas. Revisa el puerto y que el firmware nuevo este cargado.');
    end
    M = floor((numel(buf) - i0 + 1) / NB);
    F = double(reshape(buf(i0 : i0 + NB*M - 1), NB, M)');
    ok = F(:,1) == 165 & F(:,2) == 90;
    if ~all(ok)
        warning('%d tramas con cabecera incorrecta descartadas.', sum(~ok));
        F = F(ok, :);
    end

    datos.fs    = FS;
    datos.cruda = (F(:,3) + 256*F(:,4)) * K;
    datos.mav   = (F(:,5) + 256*F(:,6)) / 16 * K;
    datos.a0    = (F(:,7) + 256*F(:,8)) * K;
    datos.mano  = F(:,9);
    datos.t     = (0:size(F,1)-1)' / FS;

    fprintf('Listo: %d muestras (%.2f s) a %d Hz.\n', size(F,1), size(F,1)/FS, FS);
end

function cerrar(s)
    try
        write(s, 'T', "char");      % dejamos la placa otra vez en modo texto
        pause(0.1);
    catch
    end
    clear s
end
