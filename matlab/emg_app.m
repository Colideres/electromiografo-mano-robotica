% Aplicacion de PC del electromiografo
% Control 2 - UNP - Silva Reyes William / Valdiviezo Anton Jery
%
% Este es el archivo que se ejecuta. Primero graba la senal que manda la Nucleo
% y despues llama al analisis (FFT, parametros y comparacion de filtros).
% Las figuras y el resumen quedan en la carpeta "resultados".
%
% Antes de correrlo hay que cerrar el monitor serie del Arduino IDE (o cualquier
% terminal), porque el puerto no se puede abrir desde dos programas a la vez.

PUERTO   = "";         % "" = que lo busque solo. Si falla poner el nombre, por ejemplo "COM3"
DURACION = 20;         % segundos que va a grabar
SIMULAR  = false;      % poner true para probar sin la placa (usa una senal generada)

if SIMULAR
    datos = emg_simular(DURACION);
else
    datos = emg_adquirir(PUERTO, DURACION);
end

% Durante la grabacion conviene relajar y apretar el puno varias veces, asi el
% analisis tiene tramos de reposo y de contraccion para comparar.
R = emg_analizar(datos, 'resultados');
