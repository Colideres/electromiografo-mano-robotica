function R = emg_analizar(datos, carpeta)
% Hace todo el analisis de una grabacion de EMG.
%
% Uso:   R = emg_analizar(datos)              % datos sale de emg_adquirir o emg_simular
%        R = emg_analizar(datos, 'carpeta')   % para elegir donde guardar los resultados
%
% Lo que hacemos aqui, en orden:
%   1) le quitamos la continua a la senal y la rectificamos
%   2) sacamos la envolvente con dos filtros: la media movil (FIR, la misma que
%      corre en la Nucleo) y un pasa bajos IIR de primer orden para comparar
%   3) separamos los tramos de reposo y de contraccion
%   4) calculamos el espectro con la FFT
%   5) sacamos los parametros: RMS, MAV, frecuencia media y frecuencia mediana
%   6) comparamos los dos filtros: atenuacion, retardo, SNR y costo de calculo
%   7) revisamos que la media movil de la Nucleo coincida con la de MATLAB
%
% No usamos ningun toolbox, todo esta hecho con funciones basicas de MATLAB.
%
% Control 2 - UNP - Silva Reyes William / Valdiviezo Anton Jery

    if nargin < 2, carpeta = 'resultados'; end
    if ~exist(carpeta, 'dir'), mkdir(carpeta); end

    fs = datos.fs;  t = datos.t(:);
    N  = 200;        % muestras de la media movil. Tiene que ser el mismo valor que en el firmware

    % ------------------------------------------------------------------ 1) preparacion
    % La senal llega montada sobre 1.65 V (la polarizacion que le pusimos para el ADC),
    % asi que primero le restamos el promedio para dejarla centrada en cero.
    x  = datos.cruda(:) - mean(datos.cruda);
    xr = abs(x);     % rectificado de onda completa, lo mismo que hace el firmware

    % ------------------------------------------------------------------ 2) filtros
    % FIR: la media movil. Cada salida es el promedio de las ultimas N muestras.
    % Con N = 200 a 2 kHz la ventana dura 100 ms, que son 6 ciclos exactos de 60 Hz,
    % por eso el ruido de la red se cancela casi por completo.
    bF = ones(1, N) / N;   aF = 1;
    yF = filter(bF, aF, xr);
    % IIR: pasa bajos de primer orden,  y[n] = y[n-1] + alfa*(x[n] - y[n-1])
    % Para que la comparacion sea justa le ponemos la misma frecuencia de corte
    % que tiene la media movil.
    fcF  = 0.443 * fs / N;      % corte (-3 dB) de una media movil, sale unos 4.4 Hz
    alfa = 1 - exp(-2*pi*fcF/fs);
    bI = alfa;   aI = [1, -(1 - alfa)];
    yI = filter(bI, aI, xr);

    % ------------------------------------------------------------------ 3) zonas de reposo y de contraccion
    % No marcamos a mano cuando apretamos. Ordenamos la envolvente y tomamos la cuarta
    % parte mas baja como reposo y la cuarta parte mas alta como contraccion.
    orden = sort(yF(N:end));
    uBajo = orden(max(1, round(0.25*numel(orden))));     % percentil 25
    uAlto = orden(max(1, round(0.75*numel(orden))));     % percentil 75
    rep = false(size(yF));  act = rep;
    rep(N:end) = yF(N:end) <= uBajo;            % 25% de menor actividad -> reposo
    act(N:end) = yF(N:end) >= uAlto;            % 25% de mayor actividad -> contraccion

    % ------------------------------------------------------------------ 4) espectro por FFT
    [f, Pact] = espectro(x(act), fs);
    [~, Prep] = espectro(x(rep), fs);
    banda = f >= 20 & f <= 500;     % el EMG de superficie esta mas o menos entre 20 y 500 Hz
    Pb = Pact(banda);  fb = f(banda);
    fMedia   = sum(fb .* Pb) / sum(Pb);                         % frecuencia media (MNF)
    % la mediana es la frecuencia que parte la potencia en dos mitades iguales
    acum     = cumsum(Pb) / sum(Pb);
    fMediana = fb(find(acum >= 0.5, 1));                        % frecuencia mediana (MDF)
    [~, i60] = min(abs(f - 60));
    P60 = max(Pact(max(1,i60-2):i60+2));

    % ------------------------------------------------------------------ 5) parametros fisiologicos
    R.rms_reposo_mV      = 1000 * rms_(x(rep));
    R.rms_contraccion_mV = 1000 * rms_(x(act));
    R.mav_reposo_mV      = 1000 * mean(xr(rep));
    R.mav_contraccion_mV = 1000 * mean(xr(act));
    R.frecuencia_media_Hz   = fMedia;
    R.frecuencia_mediana_Hz = fMediana;
    R.snr_senal_dB = 20*log10(R.rms_contraccion_mV / R.rms_reposo_mV);   % contraccion respecto al reposo

    % ------------------------------------------------------------------ 6) comparacion FIR vs IIR
    fr = linspace(0, 500, 5001);
    HF = abs(freqz_(bF, aF, fr, fs));
    HI = abs(freqz_(bI, aI, fr, fs));
    at = @(H, f0) -20*log10(max(interp1(fr, H, f0), 1e-6));     % atenuacion en dB a f0

    % Para ver cuanto limpia cada filtro medimos, durante la contraccion, el nivel
    % medio de la envolvente contra lo que tiembla (su desviacion estandar).
    snrEnv = @(y) 20*log10(mean(y(act)) / std(y(act)));
    R.snr_env_sin_filtro_dB = snrEnv(xr);
    R.snr_env_FIR_dB        = snrEnv(yF);
    R.snr_env_IIR_dB        = snrEnv(yI);

    R.FIR.orden          = N - 1;
    R.FIR.corte_Hz       = fcF;
    R.FIR.aten_60Hz_dB   = at(HF, 60);
    R.FIR.aten_120Hz_dB  = at(HF, 120);
    R.FIR.retardo_ms     = 1000 * (N - 1) / 2 / fs;             % retardo de grupo constante (fase lineal)
    R.FIR.operaciones    = '2 sumas/restas + 1 division por muestra (forma recursiva)';
    R.FIR.memoria        = sprintf('%d muestras', N);

    R.IIR.orden          = 1;
    R.IIR.corte_Hz       = fcF;
    R.IIR.aten_60Hz_dB   = at(HI, 60);
    R.IIR.aten_120Hz_dB  = at(HI, 120);
    R.IIR.retardo_ms     = 1000 * (1 - alfa) / alfa / fs;       % retardo de grupo en continua
    R.IIR.operaciones    = '1 multiplicacion + 2 sumas/restas por muestra';
    R.IIR.memoria        = '1 muestra';

    % Costo de calculo: cronometramos cuanto demora cada filtro en la PC.
    % Sirve solo para comparar uno con otro, en el micro los tiempos son distintos.
    rep_ = 20;
    tic; for k = 1:rep_, filter(bF, aF, xr); end; R.FIR.tiempo_us_muestra = 1e6*toc/rep_/numel(xr);
    tic; for k = 1:rep_, filter(bI, aI, xr); end; R.IIR.tiempo_us_muestra = 1e6*toc/rep_/numel(xr);

    % ------------------------------------------------------------------ 7) Nucleo (tiempo real) vs MATLAB
    % Si el firmware esta bien, su media movil tiene que salir casi igual a la nuestra.
    % Saltamos el arranque porque ahi la ventana todavia no esta llena.
    if isfield(datos, 'mav')
        m = datos.mav(:);
        e = m(2*N:end) - yF(2*N:end);
        R.error_nucleo_vs_matlab_mV = 1000 * rms_(e);
    end

    % ================================================================== FIGURAS
    f1 = figure('Name', 'EMG en el tiempo', 'Color', 'w', 'Position', [60 60 1100 720]);
    subplot(3,1,1); plot(t, datos.cruda, 'Color', [0 .45 .74]); grid on
    ylabel('V'); title('EMG cruda en A1 (centrada en 1.65 V) - muestreo 2 kHz'); xlim([t(1) t(end)])
    subplot(3,1,2); plot(t, 1000*xr, 'Color', [.75 .75 .75]); hold on
    plot(t, 1000*yF, 'r', 'LineWidth', 1.4); plot(t, 1000*yI, 'b', 'LineWidth', 1.1); grid on
    ylabel('mV'); title('Rectificada y envolventes'); xlim([t(1) t(end)])
    legend('|x| rectificada', sprintf('FIR media movil N=%d', N), 'IIR 1er orden', 'Location', 'best')
    subplot(3,1,3); hold on; grid on
    if isfield(datos, 'mav'), plot(t, 1000*datos.mav, 'm', 'LineWidth', 1.3); end
    plot(t, 1000*yF, 'k--');
    if isfield(datos, 'a0'), yyaxis right; plot(t, datos.a0, 'Color', [0 .6 0]); ylabel('A0 (V)'); yyaxis left; end
    ylabel('mV'); xlabel('Tiempo (s)'); xlim([t(1) t(end)])
    title('Media movil en TIEMPO REAL (Nucleo) vs MATLAB, y envolvente analogica A0')
    legend('MAV Nucleo (tiempo real)', 'MAV MATLAB', 'A0 analogica', 'Location', 'best')
    guardar(f1, carpeta, '1_senal_tiempo');

    f2 = figure('Name', 'Espectro FFT', 'Color', 'w', 'Position', [90 90 1000 560]);
    semilogy(f, Pact, 'Color', [.85 .1 .1], 'LineWidth', 1.1); hold on
    semilogy(f, Prep, 'Color', [.3 .3 .3]); grid on; xlim([0 1000])
    yl = ylim; plot([60 60], yl, 'g--'); plot([fMediana fMediana], yl, 'b--');
    xlabel('Frecuencia (Hz)'); ylabel('Potencia (V^2/Hz)')
    title(sprintf('Espectro por FFT  -  f mediana = %.0f Hz,  f media = %.0f Hz', fMediana, fMedia))
    legend('Contraccion', 'Reposo', '60 Hz (red)', 'Frecuencia mediana', 'Location', 'northeast')
    guardar(f2, carpeta, '2_espectro_fft');

    f3 = figure('Name', 'FIR vs IIR', 'Color', 'w', 'Position', [120 120 1000 620]);
    subplot(2,1,1); plot(fr, 20*log10(max(HF,1e-6)), 'r', 'LineWidth', 1.3); hold on
    plot(fr, 20*log10(HI), 'b', 'LineWidth', 1.3); grid on; ylim([-80 5]); xlim([0 200])
    plot([60 60], [-80 5], 'g--'); xlabel('Frecuencia (Hz)'); ylabel('Ganancia (dB)')
    title('Respuesta en frecuencia de los filtros de envolvente')
    legend(sprintf('FIR media movil N=%d', N), 'IIR 1er orden', '60 Hz', 'Location', 'northeast')
    subplot(2,1,2); n = (0:3*N)'; esc = ones(size(n));
    plot(1000*n/fs, filter(bF, aF, esc), 'r', 'LineWidth', 1.3); hold on
    plot(1000*n/fs, filter(bI, aI, esc), 'b', 'LineWidth', 1.3); grid on
    xlabel('Tiempo (ms)'); ylabel('Salida'); title('Respuesta al escalon (retardo de cada filtro)')
    legend('FIR media movil', 'IIR 1er orden', 'Location', 'southeast')
    guardar(f3, carpeta, '3_fir_vs_iir');

    % ================================================================== RESUMEN
    L = {};
    L{end+1} = 'ELECTROMIOGRAFO - Control 2 - Universidad Nacional de Piura';
    L{end+1} = 'Silva Reyes William Jesus / Valdiviezo Anton Jery Josue';
    L{end+1} = sprintf('Captura: %.1f s a %d Hz (%d muestras)', t(end), fs, numel(t));
    L{end+1} = '';
    L{end+1} = 'PARAMETROS FISIOLOGICOS (senal en A1, despues del acondicionamiento)';
    L{end+1} = sprintf('  RMS  reposo / contraccion : %7.1f / %7.1f mV', R.rms_reposo_mV, R.rms_contraccion_mV);
    L{end+1} = sprintf('  MAV  reposo / contraccion : %7.1f / %7.1f mV', R.mav_reposo_mV, R.mav_contraccion_mV);
    L{end+1} = sprintf('  Frecuencia mediana        : %7.1f Hz', R.frecuencia_mediana_Hz);
    L{end+1} = sprintf('  Frecuencia media          : %7.1f Hz', R.frecuencia_media_Hz);
    L{end+1} = sprintf('  SNR (contraccion/reposo)  : %7.1f dB', R.snr_senal_dB);
    L{end+1} = sprintf('  Potencia en 60 Hz         : %7.2e V^2/Hz', P60);
    L{end+1} = '';
    L{end+1} = 'COMPARACION DE FILTROS DE ENVOLVENTE        FIR media movil     IIR 1er orden';
    L{end+1} = sprintf('  Orden                                   %10d %17d', R.FIR.orden, R.IIR.orden);
    L{end+1} = sprintf('  Frecuencia de corte (-3 dB)        %12.2f Hz %14.2f Hz', R.FIR.corte_Hz, R.IIR.corte_Hz);
    L{end+1} = sprintf('  Atenuacion a 60 Hz                 %15s %17s', dB_(R.FIR.aten_60Hz_dB), dB_(R.IIR.aten_60Hz_dB));
    L{end+1} = sprintf('  Atenuacion a 120 Hz                %15s %17s', dB_(R.FIR.aten_120Hz_dB), dB_(R.IIR.aten_120Hz_dB));
    L{end+1} = sprintf('  Retardo                            %12.1f ms %14.1f ms', R.FIR.retardo_ms, R.IIR.retardo_ms);
    L{end+1} = sprintf('  SNR de la envolvente               %12.1f dB %14.1f dB   (sin filtro: %.1f dB)', ...
                       R.snr_env_FIR_dB, R.snr_env_IIR_dB, R.snr_env_sin_filtro_dB);
    L{end+1} = sprintf('  Tiempo de calculo en PC            %12.4f us %14.4f us  por muestra', ...
                       R.FIR.tiempo_us_muestra, R.IIR.tiempo_us_muestra);
    L{end+1} = sprintf('  Operaciones por muestra   FIR: %s', R.FIR.operaciones);
    L{end+1} = sprintf('                            IIR: %s', R.IIR.operaciones);
    L{end+1} = sprintf('  Memoria                   FIR: %s   IIR: %s', R.FIR.memoria, R.IIR.memoria);
    if isfield(R, 'error_nucleo_vs_matlab_mV')
        L{end+1} = '';
        L{end+1} = sprintf('Media movil de la Nucleo (tiempo real) vs MATLAB: error RMS = %.2f mV', R.error_nucleo_vs_matlab_mV);
    end
    fprintf('\n%s\n', strjoin(L, newline));
    fid = fopen(fullfile(carpeta, 'resumen.txt'), 'w'); fprintf(fid, '%s\n', strjoin(L, newline)); fclose(fid);
    save(fullfile(carpeta, 'captura.mat'), 'datos', 'R');
    fprintf('\nFiguras y resumen guardados en la carpeta "%s".\n', carpeta);
end

% ---------------------------------------------------------------- funciones de apoyo
% Las escribimos nosotros para no depender del Signal Processing Toolbox.
function txt = dB_(a)
% Cuando la frecuencia cae justo en un cero del filtro la atenuacion es enorme,
% en ese caso ponemos ">100 dB" en vez de un numero que no significa nada.
    if a >= 100, txt = '>100 dB (cero)'; else, txt = sprintf('%.1f dB', a); end
end

function v = rms_(x)
    v = sqrt(mean(x(:).^2));
end

function [f, P] = espectro(x, fs)
% Espectro por el metodo de Welch: partimos la senal en tramos de 1024 muestras con
% ventana de Hann y 50% de traslape, sacamos la FFT de cada tramo y promediamos.
% Asi el espectro sale mucho mas limpio que con una sola FFT de toda la senal.
    L = 1024;  x = x(:) - mean(x);
    if numel(x) < L, x = [x; zeros(L - numel(x), 1)]; end
    w = 0.5 - 0.5*cos(2*pi*(0:L-1)'/L);
    paso = L/2;  nT = floor((numel(x) - L)/paso) + 1;
    P = zeros(L/2 + 1, 1);
    for k = 1:nT
        s = x((k-1)*paso + (1:L)) .* w;
        X = fft(s);
        P = P + abs(X(1:L/2 + 1)).^2;
    end
    P = 2 * P / (nT * fs * sum(w.^2));
    f = (0:L/2)' * fs / L;
end

function H = freqz_(b, a, f, fs)
% Respuesta en frecuencia de un filtro: evaluamos B(z)/A(z) en las frecuencias que pedimos
    z = exp(-1j * 2*pi * f(:) / fs);
    B = zeros(size(z));  A = B;
    for k = 1:numel(b), B = B + b(k) * z.^(k-1); end
    for k = 1:numel(a), A = A + a(k) * z.^(k-1); end
    H = B ./ A;
end

function guardar(fig, carpeta, nombre)
    try
        exportgraphics(fig, fullfile(carpeta, [nombre '.png']), 'Resolution', 150);
    catch
        saveas(fig, fullfile(carpeta, [nombre '.png']));
    end
end
