%% trayectoria_2R.m
% Genera una trayectoria polar (tipo rosa/epitrocoide) para un robot 2R,
% calcula la cinematica inversa y envia las referencias articulares
% por serial con el formato:  q1,q2\n   (grados)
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
omega = 0.5;     % rad/s: rapidez con que avanza el parametro t
                 % (una vuelta tarda 2*pi/omega segundos)
Ts    = 0.05;   % s, periodo de envio por serial (igual al lazo de 10 ms)

% --- Serial ---
usarSerial = false;     % false = solo simula y grafica (sin enviar)
puerto     = "/dev/ttyACM0";    % ajusta a tu puerto
baudios    = 115200;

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

%% ================== ENVIO POR SERIAL ==================
s = serialport(puerto, baudios);
configureTerminator(s, "LF");
pause(2);   % el Arduino se reinicia al abrir el puerto

% Cleanup: deja el robot quieto (ultima referencia) si se interrumpe con Ctrl+C
cleanupObj = onCleanup(@() clear('s'));

% Va primero al punto inicial y espera a que llegue
writeline(s, sprintf("%.3f,%.3f", q1d(1), q2d(1)));
disp("Moviendo al punto inicial...");
pause(3);

disp("Enviando trayectoria (Ctrl+C para detener)...");
tic;
for k = 1:numel(t)
    writeline(s, sprintf("%.3f,%.3f", q1d(k), q2d(k)));
    fprintf("%.3f,%.3f\n", q1d(k), q2d(k));
    while toc < k*Ts   % espera activa para mantener el periodo Ts
    end
end

disp("Trayectoria terminada.");
clear s;