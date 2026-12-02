%% trayectoria_2R_tiempo_real.m
% Genera una trayectoria polar (tipo rosa/epitrocoide) para un robot 2R,
% calcula la cinematica inversa, envia las referencias articulares
% por serial con el formato:  q1,q2\n   (grados)
% Y A LA VEZ lee el serial de la placa y grafica en tiempo real la
% posicion real del robot (cinematica directa con los angulos de los
% encoders incrementales).
%
% Formato esperado de cada linea que manda la placa (separada por tabs):
%   t_ms  ref1  u1  q1  abs1  [vacio]  ref2  u2  q2  abs2
%
% Curva (coordenadas en mm):
%   r(t) = Tamano + (Estilizacion/Lobulos) * cos(Lobulos*t)
%   x(t) = cos(t + alpha) * r(t) + DesfaseX
%   y(t) = sin(t + alpha) * r(t) + DesfaseY
clear; clc; close all;

%% ================== PARAMETROS ==================
% --- Robot 2R ---
L1 = 367.2;   % mm, primer eslabon (motor 1)
L2 = 250.0;   % mm, segundo eslabon (motor 2)
codo = +1;    % +1 = codo hacia un lado, -1 = codo hacia el otro

% --- Trayectoria ---
Tamano       = 150;   % mm, radio base
Estilizacion = 93;    % mm, amplitud de la modulacion
Lobulos      = 4;     % numero de lobulos (entero)
alpha        = -135*pi/180;     % rad, rotacion de la curva
DesfaseX     = 350;   % mm, centro en X
DesfaseY     = 250;     % mm, centro en Y
vueltas      = 10;     % numero de vueltas completas (t de 0 a 2*pi*vueltas)

% --- Velocidad ---
omega = 0.7;     % rad/s: rapidez con que avanza el parametro t
                 % (una vuelta tarda 2*pi/omega segundos)
Ts    = 0.02;   % s, periodo de envio por serial

% --- Serial ---
usarSerial = true;     % false = solo simula y grafica (sin enviar)
puerto     = "/dev/ttyACM0";    % ajusta a tu puerto
baudios    = 115200;

% --- Opciones ---
imprimirEnvio = false;   % true = imprime en consola cada referencia enviada
guardarDatos  = true;    % true = guarda el registro de encoders en un .mat al final

% --- Offset de los encoders respecto a la geometria (grados) ---
% Los encoders arrancan en 0 al energizar. Si en esa posicion el robot no
% esta en q1=0, q2=0 geometricos, pon aqui la posicion real de arranque.
q1_offset = 90;
q2_offset = 0;

%% ================== TRAYECTORIA ==================
desfaseangular = deg2rad(-10);
r_0 = Tamano + (Estilizacion/Lobulos)*cos(Lobulos*(-0+desfaseangular));
r_0p = (Estilizacion)*sin(Lobulos*(-0+desfaseangular));
r_0pp = -(Estilizacion*Lobulos)*cos(Lobulos*(-0+desfaseangular));



x1 = cos(alpha + desfaseangular) * r_0 + DesfaseX;
xd1 = sin(alpha + desfaseangular)*r_0 + cos(alpha + desfaseangular)*r_0p;
xdd1 = -cos(alpha + desfaseangular)*r_0 + 2*sin(alpha+desfaseangular)*r_0p + cos(alpha + desfaseangular)*r_0pp;
y1 = sin(alpha + desfaseangular) * r_0 + DesfaseY;
dy1 = -cos(alpha + desfaseangular)*r_0 + sin(alpha + desfaseangular)*r_0p;
ddy1 = -sin(alpha + desfaseangular)*r_0 - 2*cos(alpha + desfaseangular)*r_0p + sin(alpha + desfaseangular)*r_0pp;

% --- Condiciones de frontera (derivadas respecto a t) ---
x0 = 150; y0 = -150;            % <-- punto inicial ALCANZABLE (117.2 < dist < 617.2)
v0 = [0 0]; a0 = [0 0];
v1 = [xd1 dy1]; a1 = [xdd1 ddy1];

t = 0 : omega*Ts : 2*pi*vueltas;
t_0 = 2*pi;

tau = min(t/t_0, 1);         % 0..1 en la aproximacion

h0 = 1 - 10*tau.^3 + 15*tau.^4 - 6*tau.^5;
h1 = tau - 6*tau.^3 + 8*tau.^4 - 3*tau.^5;
h2 = 0.5*tau.^2 - 1.5*tau.^3 + 1.5*tau.^4 - 0.5*tau.^5;
h3 = 10*tau.^3 - 15*tau.^4 + 6*tau.^5;
h4 = -4*tau.^3 + 7*tau.^4 - 3*tau.^5;
h5 = 0.5*tau.^3 - tau.^4 + 0.5*tau.^5;

xa = x0*h0 + v0(1)*t_0*h1 + a0(1)*t_0^2*h2 + x1*h3 + v1(1)*t_0*h4 + a1(1)*t_0^2*h5;
ya = y0*h0 + v0(2)*t_0*h1 + a0(2)*t_0^2*h2 + y1*h3 + v1(2)*t_0*h4 + a1(2)*t_0^2*h5;

% --- Curva principal ---
r  = Tamano + (Estilizacion/Lobulos)*cos(Lobulos*(-t + t_0 + desfaseangular));
xc = cos((-t + t_0) + desfaseangular + alpha).*r + DesfaseX;
yc = sin((-t + t_0) + desfaseangular + alpha).*r + DesfaseY;

x = xa.*(t <= t_0) + xc.*(t > t_0);
y = ya.*(t <= t_0) + yc.*(t > t_0);


%% ================== CINEMATICA INVERSA ==================
d2 = x.^2 + y.^2;
c2 = (d2 - L1^2 - L2^2) / (2*L1*L2);

if any(abs(c2) > 1)
    n = sum(abs(c2) > 1);
    max(d2)
    error("La trayectoria sale del espacio de trabajo (%d puntos). " + ...
          "Alcance valido: %.1f a %.1f mm desde la base. " + ...
          "Ajusta Tamano, Estilizacion o los desfases.", ...
          n, abs(L1-L2), L1+L2);
end

q2 = codo * acos(c2);
q1 = atan2(y, x) - atan2(L2*sin(q2), L1 + L2*cos(q2));

q1 = unwrap(q1);   % evita saltos de +-180 grados
q2 = unwrap(q2);

q1d = rad2deg(q1) + q1_offset;
q2d = rad2deg(q2) + q2_offset;

%% ================== VISTA PREVIA ==================
figure('Name','Trayectoria 2R');
subplot(1,2,1);
plot(x, y, 'b'); hold on; axis equal; grid on;
plot(0, 0, 'ks', 'MarkerFaceColor','k');
xlabel('x [mm]'); ylabel('y [mm]'); title('Trayectoria en el plano');
subplot(1,2,2);
plot(t/omega, q1d, t/omega, q2d); grid on;
xlabel('tiempo [s]'); ylabel('grados');
legend('q1 (motor 1)','q2 (motor 2)'); title('Referencias articulares');

fprintf("Puntos: %d | Duracion: %.1f s | Vuelta: %.1f s\n", ...
        numel(t), numel(t)*Ts, 2*pi/omega);

if ~usarSerial
    disp("usarSerial = false: solo simulacion, no se envio nada.");
    return;
end

%% ================== SERIAL ==================
s = serialport(puerto, baudios);
configureTerminator(s, "LF");
s.Timeout = 1;
pause(2);          % la placa puede reiniciarse al abrir el puerto
flush(s);          % descarta lo que haya llegado mientras tanto

% Cleanup: cierra el puerto si se interrumpe con Ctrl+C o falla algo
cleanupObj = onCleanup(@() cerrarSerial(s));

try
    readline(s);   % descarta la primera linea (puede venir cortada)
catch
    warning("La placa no esta mandando datos por serial todavia.");
end

%% ================== FIGURA EN TIEMPO REAL ==================
P.L1 = L1;  P.L2 = L2;
P.q1_offset = q1_offset;  P.q2_offset = q2_offset;

fig = figure('Name','Tiempo real 2R','Color','w');

% --- Plano XY: referencia, trayectoria real y brazo ---
axXY = subplot(2,2,[1 3]); hold(axXY,'on'); grid(axXY,'on');
hRef = plot(axXY, x, y, '--', 'Color',[0.6 0.6 0.6], 'LineWidth',1);
H.real  = animatedline(axXY, 'Color','r', 'LineWidth',1.5);
H.brazo = plot(axXY, [0 0 0], [0 0 0], '-o', 'Color',[0.1 0.3 0.8], ...
               'LineWidth',2.5, 'MarkerFaceColor','k');
plot(axXY, 0, 0, 'ks', 'MarkerFaceColor','k');
xl = [min([x 0]) max([x 0])];
yl = [min([y 0]) max([y 0])];
mrg = 0.1*max(diff(xl), diff(yl));
xlim(axXY, xl + [-mrg mrg]);  ylim(axXY, yl + [-mrg mrg]);
daspect(axXY, [1 1 1]);
xlabel(axXY,'x [mm]'); ylabel(axXY,'y [mm]');
title(axXY,'Trayectoria real (encoders)');
legend(axXY, [hRef H.real H.brazo], {'Referencia','Real','Robot'}, 'Location','best');

% --- q1: referencia vs encoder ---
ax1 = subplot(2,2,2); hold(ax1,'on'); grid(ax1,'on');
H.r1 = plot(ax1, NaN, NaN, 'b--');
H.m1 = plot(ax1, NaN, NaN, 'r');
ylabel(ax1,'q1 [deg]'); title(ax1,'Motor 1');
legend(ax1, {'ref','encoder'}, 'Location','best');

% --- q2: referencia vs encoder ---
ax2 = subplot(2,2,4); hold(ax2,'on'); grid(ax2,'on');
H.r2 = plot(ax2, NaN, NaN, 'b--');
H.m2 = plot(ax2, NaN, NaN, 'r');
xlabel(ax2,'tiempo [s]'); ylabel(ax2,'q2 [deg]'); title(ax2,'Motor 2');
legend(ax2, {'ref','encoder'}, 'Location','best');

% --- Registro de lo que reporta la placa ---
D.t0 = NaN;
D.t = [];   D.ref1 = [];  D.q1 = [];
D.ref2 = []; D.q2 = [];
D.x = [];   D.y = [];

%% ================== ENVIO + GRAFICA ==================
% Va primero al punto inicial y espera a que llegue (graficando)
writeline(s, sprintf("%.3f,%.3f", q1d(1), q2d(1)));
disp("Moviendo al punto inicial...");
tic;
while toc < 3 && isvalid(fig)
    D = leerSerial(s, D, P, H);
    actualizarGrafica(D, H, P);
    pause(0.02);
end

disp("Enviando trayectoria (cierra la figura o Ctrl+C para detener)...");
tic;
for k = 1:numel(t)
    if ~isvalid(fig)
        disp("Figura cerrada: trayectoria detenida.");
        break;
    end

    % 1) Enviar la referencia
    writeline(s, sprintf("%.3f,%.3f", q1d(k), q2d(k)));
    if imprimirEnvio
        fprintf("%.3f,%.3f\n", q1d(k), q2d(k));
    end

    % 2) Leer lo que reporto la placa y actualizar la grafica
    D = leerSerial(s, D, P, H);
    actualizarGrafica(D, H, P);

    % 3) Esperar para mantener el periodo Ts
    while toc < k*Ts
    end
end

disp("Trayectoria terminada.");

if guardarDatos && ~isempty(D.t)
    nombre = char("registro_" + string(datetime('now','Format','yyyyMMdd_HHmmss')) + ".mat");
    save(nombre, '-struct', 'D');
    fprintf("Registro guardado en %s\n", nombre);
end

cerrarSerial(s);
clear s;

%% ================== FUNCIONES LOCALES ==================
function D = leerSerial(s, D, P, H)
% Lee todas las lineas disponibles, calcula la posicion (cinematica
% directa) y agrega los puntos nuevos a la trayectoria real.
    xs = [];  ys = [];
    while s.NumBytesAvailable > 0
        v = sscanf(char(readline(s)), '%f');
        % v = [t_ms ref1 u1 q1 abs1 ref2 u2 q2 abs2]
        if numel(v) < 9, continue; end

        if isnan(D.t0), D.t0 = v(1); end

        q1g = deg2rad(v(4) - P.q1_offset);   % angulo geometrico motor 1
        q2g = deg2rad(v(8) - P.q2_offset);   % angulo geometrico motor 2
        xe = P.L1*cos(q1g) + P.L2*cos(q1g + q2g);
        ye = P.L1*sin(q1g) + P.L2*sin(q1g + q2g);

        D.t(end+1)    = (v(1) - D.t0)/1000;
        D.ref1(end+1) = v(2);
        D.q1(end+1)   = v(4);
        D.ref2(end+1) = v(6);
        D.q2(end+1)   = v(8);
        D.x(end+1)    = xe;
        D.y(end+1)    = ye;

        xs(end+1) = xe;  %#ok<AGROW>
        ys(end+1) = ye;  %#ok<AGROW>
    end
    if ~isempty(xs)
        addpoints(H.real, xs, ys);
    end
end

function actualizarGrafica(D, H, P)
    if isempty(D.t), return; end

    set(H.r1, 'XData', D.t, 'YData', D.ref1);
    set(H.m1, 'XData', D.t, 'YData', D.q1);
    set(H.r2, 'XData', D.t, 'YData', D.ref2);
    set(H.m2, 'XData', D.t, 'YData', D.q2);

    % Brazo: base -> codo -> efector final (ultima lectura)
    q1g = deg2rad(D.q1(end) - P.q1_offset);
    xe = P.L1*cos(q1g);
    ye = P.L1*sin(q1g);
    set(H.brazo, 'XData', [0 xe D.x(end)], 'YData', [0 ye D.y(end)]);

    drawnow limitrate;
end

function cerrarSerial(s)
    if isvalid(s)
        delete(s);
    end
end