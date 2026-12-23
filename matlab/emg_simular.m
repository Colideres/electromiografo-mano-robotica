function datos = emg_simular(duracion)
% Arma una senal EMG de mentira con el mismo formato que devuelve emg_adquirir.
% La hicimos para poder probar el analisis sin tener la placa conectada.
% Es ruido filtrado entre 20 y 450 Hz que aparece y desaparece cada 2 segundos
% (como si apretaramos y soltaramos el puno), mas un poco de 60 Hz de la red.
    if nargin < 1, duracion = 10; end
    fs = 2000;  N = 200;
    t  = (0:duracion*fs-1)' / fs;
    rng(1);
    act = double(mod(t, 4) > 2);                              % 2 s reposo, 2 s contraccion
    act = filter(ones(1,200)/200, 1, act);                    % transiciones suaves
    ruido = randn(size(t));
    [b, a] = pasabanda(fs);
    emg = filter(b, a, ruido);  emg = emg / std(emg);
    x = 0.02*randn(size(t)) + 0.35*act.*emg + 0.03*sin(2*pi*60*t);   % fondo + EMG + 60 Hz
    datos.fs = fs;  datos.t = t;
    datos.cruda = min(max(1.65 + x, 0), 3.3);
    datos.mav   = filter(ones(1,N)/N, 1, abs(x));
    datos.a0    = 0.4 + 2*datos.mav;
    datos.mano  = double(datos.a0 > 0.7);
end

function [b, a] = pasabanda(fs)
% Pasa banda sencillo de 20 a 450 Hz. Lo sacamos restando dos pasa bajos de primer
% orden, no es muy fino pero alcanza para que el ruido se parezca a un EMG.
    a1 = exp(-2*pi*450/fs);  a2 = exp(-2*pi*20/fs);
    b = conv([1-a1 0], [1 -a2]) - conv([1-a2 0], [1 -a1]);
    a = conv([1 -a1], [1 -a2]);
end
