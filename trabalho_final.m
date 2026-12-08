%% Definição do Robô
clc;
clear;
close all;

% Dimensoes geometricas (m)
a(1) = 0.06;
a(2) = 0.45;
a(3) = 0.15;

limite_d1 = 1.6;
% Definicao das juntas

% Junta 1: prismatica
L(1) = Link('theta', 0, ...
            'a', a(1), ...
            'alpha', -pi/2, ...
            'prismatic');

% Junta 2: rotacional
L(2) = Link('d', 0, ...
            'a', a(2), ...
            'alpha', 0);

% Junta 3: rotacional
L(3) = Link('d', 0, ...
            'a', a(3), ...
            'alpha', 0);

% Limites das juntas
L(1).qlim = [0 limite_d1];
L(2).qlim = deg2rad([-180 180]);
L(3).qlim = deg2rad([-180 180]);

% Criacao do robo
robot = SerialLink(L, 'name', 'Manipulador PRR');

% Calculo da cinematica inversa
function q_inv = inversa(a,x,z,beta)

c2 = (x - a(1) - a(3)*cos(beta))/a(2);

if c2>1
    fprintf('a posição não pode ser alcançada');
end


theta2 = acos(c2);
theta3 = beta - theta2;
d1 = z + a(2)*sin(theta2) + a(3)*sin(beta);
q_inv = [d1 theta2 theta3];
end

function [M, V, Fg] = kane_PRR(q, u, a, m)
    th2 = q(2) + pi/2;         % theta2 de Kane (medido a partir do eixo prismatico)
    th3 = q(3) - pi/2;         % theta3 de Kane
    phi = th2 + th3;           % = beta
    A   = m(2)/2 + m(3);

    % Matriz de massa
    M = [ m(1)+m(2)+m(3),          -A*a(2)*sin(th2),             -m(3)*(a(3)/2)*cos(phi);
         -A*a(2)*sin(th2),          (m(2)/3+m(3))*a(2)^2,        -m(3)*a(2)*a(3)*sin(th3)/2;
         -m(3)*(a(3)/2)*cos(phi),  -m(3)*a(2)*a(3)*sin(th3)/2,    m(3)*a(3)^2/3 ];

    % Termos de velocidade (centripetos/Coriolis)
    V = [ -A*a(2)*cos(th2)*u(2)^2 + m(3)*(a(3)/2)*sin(phi)*u(3)^2;
          -m(3)*(a(2)*a(3)/2)*cos(th3)*u(3)^2;
           m(3)*(a(2)*a(3)/2)*cos(th3)*u(2)^2 ];

    % Forcas generalizadas da gravidade (gravidade em -j)
    g=9.81;
    Fg = [  0;
           -A*g*a(2)*cos(th2);
            m(3)*g*(a(3)/2)*sin(phi) ];
end

%% Cinematica_Direta
% Posição inicial
d1 = 0.15;
theta2 = deg2rad(30);
theta3 = deg2rad(45);

q_dir = [d1 theta2 theta3];

% Visualizacao
robot.plot(q_dir);

robot.teach(q_dir)


%% Cinematica Inversa

% Posição solicitada
x_d = 0.5;
z_d = 0.195;
beta_d = deg2rad(-75);

q_inv = inversa(a,x_d,z_d,beta_d);

robot.plot(q_inv);

% Resultados
fprintf('Resultados da cinematica inversa:\n');
fprintf('d1     = %.4f m\n', q_inv(1));
fprintf('theta2 = %.4f graus\n', rad2deg(q_inv(2)));
fprintf('theta3 = %.4f graus\n', rad2deg(q_inv(3)));

% Verificacao pelos limites das juntas
if q_inv(1) < 0 || q_inv(1) > limite_d1
    warning('O deslocamento d1 esta fora dos limites definidos no modelo.');
end

%%

%Parametros do tubo ao qual sera executado a trajetoria
xc = 0.149;      % centro, coordenada x [m]
zc = 0.1;      % centro, coordenada z [m]
R  = 0.08415;      % raio [m]
N  = 30;        % numero de pontos

% interpolação dos pontos por polinomio de 5° grau
s = jtraj(0, 2*pi, N);

q_traj = zeros(N, 3);

for i = 1:N
    x_t    = xc + R*cos(s(i));
    z_t    = zc + R*sin(s(i));
    beta_t = pi - s(i);
    q_traj(i,:) = inversa(a,x_t, z_t, beta_t);   % sua função de CI
end

% Animacao
figure;

robot.plot(q_traj, ...
    'workspace', [-0.5 1.2 -0.4 0.4 -0.5 1.6], ...
    'trail', {'b', 'LineWidth', 2}, ...
    'trail', {'b', 'LineWidth', 2}, ...
    'jointdiam', 0.8, ...      % diametro dos cilindros das juntas (padrao: 5)
    'jaxes', ...             % opcional: mostra os eixos das juntas
    'noshadow', ...          % remove a sombra no chao
    'noname');               % remove o nome do robo

%% Trajetoria

%convencao Xd = derivada de X

xc = 0.149;
zc = 0.1;
R = 0.08415;     % centro e raio do tubo [m]

T  = 10; %tempo da trajetoria                                  
N  = 100; %numero de pontos
t  = linspace(0, T, N)';

% Angulo que calcula a posição no circulo
[phi, phid, phidd] = jtraj(0, 2*pi, t);

% Tarefa [x; z; beta]: posicao, velocidade e aceleracao (analiticas)
q_traj = zeros(N, 3);

for i = 1:N
    x_t    = xc + R*cos(phi(i));
    z_t    = zc + R*sin(phi(i));
    beta_t = pi - phi(i);
    q_traj(i,:) = inversa(a,x_t, z_t, beta_t);
end
%derivadas
xi_d  = [-R*sin(phi).*phid,  R*cos(phi).*phid,  -phid];
xi_dd = [-R*cos(phi).*phid.^2 - R*sin(phi).*phidd,-R*sin(phi).*phid.^2 + R*cos(phi).*phidd,-phidd];

%% Dinamica ao longo da trajetoria (Kane)
%massas das juntas
m=zeros(1,3);
m(1) = 2;
m(2) =2.5;
m(3) = 5.0;

qd_traj  = zeros(N,3);
qdd_traj = zeros(N,3);
tau_traj = zeros(N,3);

for i = 1:N
    q  = q_traj(i,:);
    beta = q(2) + q(3);

    % Jacobiana
    Ju  = [0, -a(2)*sin(q(2)), -a(3)*sin(beta);
           1, -a(2)*cos(q(2)), -a(3)*cos(beta);
           0,  0,               1];

    % Velocidades
    u = Ju \ xi_d(i,:)';

    % Derivada da Jacobiana
    Jud = [0, -a(2)*cos(q(2))*u(2), -a(3)*cos(beta)*u(3);
           0,  a(2)*sin(q(2))*u(2),  a(3)*sin(beta)*u(3);
           0,  0,                    0];
    %Aceleracao
    ud = Ju \ (xi_dd(i,:)' - Jud*u);

    %M * u' + V = F
    [M, V, Fg] = kane_PRR(q, u, a, m);
    F = M*ud + V - Fg;                  % F = [F1; tau2 - tau3; tau3]

    tau_traj(i,:) = [F(1), F(2) + F(3), F(3)];    % [F1, tau2, tau3]

    % Velocidade/aceleracao das juntas
    qd_traj(i,:)  = [u(1),  u(2),  u(3)  - u(2)];
    qdd_traj(i,:) = [ud(1), ud(2), ud(3) - ud(2)];
end

%% Animacao
figure;
robot.plot(q_traj, ...
    'workspace', [-0.5 1.2 -0.4 0.4 -0.5 1.6], ...
    'trail', {'b', 'LineWidth', 2}, ...
    'jointdiam', 0.8, ...
    'noshadow', ...
    'noname');

%% Grafico de posicao
figure('Name', 'Posicao');
subplot(3,1,1);
plot(t, q_traj(:,1), 'LineWidth', 1.5); grid on;
ylabel('d_1 [m]'); title('Posicao - Junta 1 (prismatica)');
subplot(3,1,2);
plot(t, rad2deg(q_traj(:,2)), 'LineWidth', 1.5); grid on;
ylabel('\theta_2 [graus]'); title('Posicao - Junta 2');
subplot(3,1,3);
plot(t, rad2deg(q_traj(:,3)), 'LineWidth', 1.5); grid on;
ylabel('\theta_3 [graus]'); title('Posicao - Junta 3');
xlabel('Tempo [s]');

% Grafico de velocidade
figure('Name', 'Velocidade');
subplot(3,1,1);
plot(t, qd_traj(:,1), 'LineWidth', 1.5); grid on;
ylabel('d_1'' [m/s]'); title('Velocidade - Junta 1 (prismatica)');
subplot(3,1,2);
plot(t, rad2deg(qd_traj(:,2)), 'LineWidth', 1.5); grid on;
ylabel('\theta_2'' [graus/s]'); title('Velocidade - Junta 2');
subplot(3,1,3);
plot(t, rad2deg(qd_traj(:,3)), 'LineWidth', 1.5); grid on;
ylabel('\theta_3'' [graus/s]'); title('Velocidade - Junta 3');
xlabel('Tempo [s]');

% Grafico de aceleracao
figure('Name', 'Aceleracao');
subplot(3,1,1);
plot(t, qdd_traj(:,1), 'LineWidth', 1.5); grid on;
ylabel('d_1'''' [m/s^2]'); title('Aceleracao - Junta 1 (prismatica)');
subplot(3,1,2);
plot(t, rad2deg(qdd_traj(:,2)), 'LineWidth', 1.5); grid on;
ylabel('\theta_2'''' [graus/s^2]'); title('Aceleracao - Junta 2');
subplot(3,1,3);
plot(t, rad2deg(qdd_traj(:,3)), 'LineWidth', 1.5); grid on;
ylabel('\theta_3'''' [graus/s^2]'); title('Aceleracao - Junta 3');
xlabel('Tempo [s]');

% Grafico de torque e forca
figure('Name', 'Forcas');
subplot(3,1,1);
plot(t, tau_traj(:,1), 'LineWidth', 1.5); grid on;
ylabel('F_1 [N]'); title('Forca Junta 1');
subplot(3,1,2);
plot(t, tau_traj(:,2), 'LineWidth', 1.5); grid on;
ylabel('\tau_2 [Nm]'); title('Torque Junta 2');
subplot(3,1,3);
plot(t, tau_traj(:,3), 'LineWidth', 1.5); grid on;
ylabel('\tau_3 [Nm]'); title('Torque Junta 3');
xlabel('Tempo [s]');
