
% Parámetros

s = tf('s');

G1 = 4272/(s^2 + 664.7*s + 25.38);
G2 = 124.8/(s^2 + 39.75*s + 5.234e-9);

[num1, den1] = tfdata(G1, 'v');
[num2, den2] = tfdata(G2, 'v');

%%rlocus(G2)




kp2 = 3.17;
kd2 = 0;
ki2 = 0;
    
% Controlador proporcional-derivativo
C1 = (14.136)*(s+25)/(s+1000);

C2 = kp2 + kd2*s + ki2/s;

[num3, den3] = tfdata(C1, 'v');
[num4, den4] = tfdata(C2, 'v');

openLoop1 = C1*G1;
openLoop2 = C2*G2;
%margin(openLoop1)


closedLoop1 = feedback(openLoop1, 1);
closedLoop2= feedback(openLoop1, 1);

% Respuesta al escalón de ambos sistemas en lazo cerrado
% figure;
% step(closedLoop1);
% grid on;
% figure;
% step(closedLoop2);
% grid on;


