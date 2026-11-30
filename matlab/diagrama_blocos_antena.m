%% Diagrama de blocos - Controle PID de posição de azimute de antena
% Planta: NISE, N. S. Engenharia de Sistemas de Controle, 6. ed., LTC
%         (sistema de posição de azimute de antena, Configuração 1).
%
% O script faz duas coisas:
%   Parte 1 - monta as funções de transferência com a Control System Toolbox
%             e mostra polos, respostas e o amortecimento.
%   Parte 2 - desenha o diagrama de blocos no Simulink, em malha aberta e em
%             malha fechada com o PID, e simula os dois modelos.
%
% Requisitos: MATLAB com Control System Toolbox (Parte 1) e Simulink (Parte 2).
% Se não tiver o Simulink, deixe usarSimulink = false.

clear; clc; close all;
usarSimulink = true;

%% Parâmetros da planta (Nise, Configuração 1)
Kpot = 0.318;   % potenciômetros de entrada e de realimentação (V/rad)
K1   = 100;     % ganho do amplificador de potência
a    = 100;     % polo do amplificador de potência
Km   = 2.083;   % ganho do motor e carga
am   = 1.71;    % polo do motor e carga
Kg   = 0.1;     % relação de engrenagens

%% Controlador escolhido (relé + Tyreus-Luyben)
Kp = 1075;      % proporcional
Ki = 955.9;     % integral (1/s)
Kd = 87.2;      % derivativo (s)
N  = 10;        % filtro do derivativo: Tf = Td/N = Kd/(Kp*N)
Tf = Kd/(Kp*N);
Nf = 1/Tf;      % coeficiente de filtro do bloco PID do Simulink (rad/s)

ref    = 1;     % degrau na referência (rad)
tfinal = 3;     % tempo de simulação em malha fechada (s)
tMA    = 10;    % tempo de simulação em malha aberta (s)

%% ===================== PARTE 1: Control System Toolbox ==================
s  = tf('s');
Ga = K1/(s + a);                % amplificador de potência
Gm = Km*Kg/(s*(s + am));        % motor e carga com a engrenagem
P  = Ga*Gm;                     % planta: theta_o / U
G  = Kpot*P;                    % ramo direto equivalente (realimentação unitária)
C  = pid(Kp, Ki, Kd, Tf);       % PID paralelo com filtro no derivativo

T  = feedback(C*G, 1);          % theta_o / theta_i
Tu = feedback(Kpot*C, P);       % U / theta_i = Kpot*C/(1 + Kpot*C*P)

disp('Planta P(s) = theta_o/U:');         P
disp('Polos da planta:');                 disp(pole(P))

% Malha aberta: degrau de 1 V em U
figure('Name','Malha aberta');
step(P, tMA); grid on;
title('Resposta em malha aberta (U = 1 V)'); ylabel('\theta_o (rad)');

% Routh (fechamento com ganho K): s^3 + (a+am)s^2 + a*am*s + kG*K
kG  = Kpot*K1*Km*Kg;            % ganho do ramo direto G(s)
Kcr = (a + am)*a*am/kG;
wcr = sqrt(a*am);
fprintf('Routh: estável para 0 < K < %.1f ; wcr = %.2f rad/s ; Pcr = %.3f s\n', ...
        Kcr, wcr, 2*pi/wcr);

% Malha fechada com o PID
figure('Name','Malha fechada');
subplot(2,1,1); step(ref*T, tfinal); grid on;
title('Saída \theta_o(t)'); ylabel('\theta_o (rad)');
subplot(2,1,2); step(ref*Tu, tfinal); grid on;
title('Sinal de controle u(t)'); ylabel('u (V)');

disp('Desempenho da resposta ao degrau:'); disp(stepinfo(ref*T))

figure('Name','Polos em malha fechada');
pzmap(T); grid on;

disp('Raízes, fator de amortecimento e frequência natural:');
damp(T)

%% ===================== PARTE 2: Simulink ===============================
if usarSimulink
    opts = {'autorouting','on'};

    % ---------- Malha aberta: U -> Amplificador -> Motor e carga -> theta_o
    mdlMA = 'antena_malha_aberta';
    if bdIsLoaded(mdlMA), close_system(mdlMA, 0); end
    new_system(mdlMA); open_system(mdlMA);

    add_block('simulink/Sources/Step', [mdlMA '/U_degrau_1V'], ...
        'Time','0', 'Before','0', 'After','1', 'Position',[40 95 70 125]);
    add_block('simulink/Continuous/Transfer Fcn', [mdlMA '/Amplificador'], ...
        'Numerator','[K1]', 'Denominator','[1 a]', 'Position',[120 90 210 130]);
    add_block('simulink/Continuous/Transfer Fcn', [mdlMA '/Motor_e_carga'], ...
        'Numerator','[Km*Kg]', 'Denominator','[1 am 0]', 'Position',[260 90 370 130]);
    add_block('simulink/Sinks/Scope', [mdlMA '/theta_o'], 'Position',[430 95 460 125]);

    add_line(mdlMA, 'U_degrau_1V/1',   'Amplificador/1',  opts{:});
    add_line(mdlMA, 'Amplificador/1',  'Motor_e_carga/1', opts{:});
    add_line(mdlMA, 'Motor_e_carga/1', 'theta_o/1',       opts{:});

    set_param(mdlMA, 'StopTime', num2str(tMA));
    save_system(mdlMA);

    % ---------- Malha fechada com PID
    % theta_i -> Kpot -> (+) -> PID -> Amplificador -> Motor e carga -> theta_o
    %                    (-) <- Kpot <------------------------------------'
    mdlMF = 'antena_malha_fechada_pid';
    if bdIsLoaded(mdlMF), close_system(mdlMF, 0); end
    new_system(mdlMF); open_system(mdlMF);

    add_block('simulink/Sources/Step', [mdlMF '/theta_i'], ...
        'Time','0', 'Before','0', 'After','ref', 'Position',[30 95 60 125]);
    add_block('simulink/Math Operations/Gain', [mdlMF '/Kpot_entrada'], ...
        'Gain','Kpot', 'Position',[100 95 150 125]);
    add_block('simulink/Math Operations/Sum', [mdlMF '/Soma'], ...
        'Inputs','|+-', 'IconShape','round', 'Position',[190 100 210 120]);
    add_block('simulink/Continuous/PID Controller', [mdlMF '/PID'], ...
        'P','Kp', 'I','Ki', 'D','Kd', 'N','Nf', 'Position',[250 90 320 130]);
    add_block('simulink/Continuous/Transfer Fcn', [mdlMF '/Amplificador'], ...
        'Numerator','[K1]', 'Denominator','[1 a]', 'Position',[370 90 460 130]);
    add_block('simulink/Continuous/Transfer Fcn', [mdlMF '/Motor_e_carga'], ...
        'Numerator','[Km*Kg]', 'Denominator','[1 am 0]', 'Position',[510 90 620 130]);
    add_block('simulink/Sinks/Scope', [mdlMF '/theta_o'], 'Position',[700 95 730 125]);
    add_block('simulink/Math Operations/Gain', [mdlMF '/Kpot_realimentacao'], ...
        'Gain','Kpot', 'Orientation','left', 'Position',[400 190 450 220]);
    add_block('simulink/Sinks/Scope', [mdlMF '/u_sinal_de_controle'], ...
        'Position',[400 20 430 50]);

    add_line(mdlMF, 'theta_i/1',            'Kpot_entrada/1',        opts{:});
    add_line(mdlMF, 'Kpot_entrada/1',       'Soma/1',                opts{:});
    add_line(mdlMF, 'Soma/1',               'PID/1',                 opts{:});
    add_line(mdlMF, 'PID/1',                'Amplificador/1',        opts{:});
    add_line(mdlMF, 'PID/1',                'u_sinal_de_controle/1', opts{:});
    add_line(mdlMF, 'Amplificador/1',       'Motor_e_carga/1',       opts{:});
    add_line(mdlMF, 'Motor_e_carga/1',      'theta_o/1',             opts{:});
    add_line(mdlMF, 'Motor_e_carga/1',      'Kpot_realimentacao/1',  opts{:});
    add_line(mdlMF, 'Kpot_realimentacao/1', 'Soma/2',                opts{:});

    set_param(mdlMF, 'StopTime', num2str(tfinal), 'MaxStep', '1e-4');
    save_system(mdlMF);

    % Simula e abre os osciloscópios
    sim(mdlMA);  open_system([mdlMA '/theta_o']);
    sim(mdlMF);  open_system([mdlMF '/theta_o']);  open_system([mdlMF '/u_sinal_de_controle']);
end
