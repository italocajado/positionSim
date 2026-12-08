%% PositionSim - Projeto completo no MATLAB: itens 1 a 11 do trabalho
% Controle PID de posição de azimute de antena.
% Planta: NISE, N. S. Engenharia de Sistemas de Controle, 6. ed., LTC
%         (sistema de posição de azimute de antena, Configuração 1).
%
% Como usar: rode tudo com Run, ou uma seção por vez com Run Section
% (comece sempre pela seção "Parâmetros").
% Requisitos: Control System Toolbox. O ensaio do relé (item 8) e os
% diagramas de blocos (item 5) usam o Simulink; sem ele, deixe
% usarSimulink = false e o item 8 usa os valores medidos no relatório.

clear; clc; close all;
usarSimulink = true;

%% Parâmetros (Nise, Configuração 1)
Kpot = 0.318;   % potenciômetros (V/rad)
K1   = 100;     % ganho do amplificador de potência
a    = 100;     % polo do amplificador de potência
Km   = 2.083;   % ganho do motor e carga
am   = 1.71;    % polo do motor e carga
Kg   = 0.1;     % engrenagem
N    = 10;      % filtro do derivativo (Tf = Td/N) usado nas simulações
ref  = 1;       % degrau na referência (rad)
s = tf('s');

%% Item 1 - Planta, variável controlada e variável manipulada
fprintf('\n===== ITEM 1 =====\n');
fprintf('Planta: posição de azimute de antena (Nise, 6. ed., Configuração 1)\n');
fprintf('Variável controlada: posição angular da antena, theta_o (rad)\n');
fprintf('Variável manipulada: tensão U no amplificador de potência (saída do PID)\n');

%% Item 2 - Função de transferência e polos
fprintf('\n===== ITEM 2 =====\n');
Ga = K1/(s + a);               % amplificador de potência
Gm = Km*Kg/(s*(s + am));       % motor e carga com engrenagem
P  = Ga*Gm;                    % planta theta_o/U
G  = Kpot*P;                   % ramo direto equivalente (realimentação unitária)
disp('P(s) = theta_o/U:'); P %#ok<NOPTS>
disp('G(s) = Kpot*P(s):'); G %#ok<NOPTS>
disp('Polos da planta:'); disp(pole(P));
disp('Zeros da planta:'); disp(zero(P));
figure('Name','Item 2 - Polos da planta'); pzmap(P); grid on;
title('Item 2 - Polos da planta em malha aberta');

%% Item 3 - Resposta em malha aberta
fprintf('\n===== ITEM 3 =====\n');
figure('Name','Item 3 - Malha aberta');
step(P, 10); grid on;
title('Item 3 - Resposta em malha aberta (U = 1 V)'); ylabel('\theta_o (rad)');
fprintf('isstable(P) = %d (0 = não é estável: polo na origem, marginalmente estável)\n', isstable(P));
fprintf('Inclinação da rampa após o transitório: %.4f rad/s\n', K1*Km*Kg/(a*am));

%% Item 4 - Critério de Routh (fechando a malha com ganho K)
fprintf('\n===== ITEM 4 =====\n');
kG  = Kpot*K1*Km*Kg;           % ganho de G(s)
c2  = a + am; c1 = a*am;       % s^3 + c2 s^2 + c1 s + kG*K
Kcr = c2*c1/kG; wcr = sqrt(c1); Pcr = 2*pi/wcr;
fprintf('Equação característica: s^3 + %.2fs^2 + %.2fs + %.4fK = 0\n', c2, c1, kG);
fprintf('Arranjo de Routh:\n');
fprintf('  s^3 | 1                                | %.2f\n', c1);
fprintf('  s^2 | %.2f                           | %.4fK\n', c2, kG);
fprintf('  s^1 | (%.2f - %.4fK)/%.2f   | 0\n', c2*c1, kG, c2);
fprintf('  s^0 | %.4fK\n', kG);
fprintf('Estável para 0 < K < %.1f ; wcr = %.3f rad/s ; Pcr = %.4f s\n', Kcr, wcr, Pcr);
[GmMarg, ~, Wcg] = margin(G);
fprintf('Conferência com margin(G): margem de ganho = %.1f ; Wcg = %.3f rad/s\n', GmMarg, Wcg);
disp('Polos com K = 2000 (estável):');  disp(pole(feedback(2000*G, 1)));
disp('Polos com K = 3000 (instável):'); disp(pole(feedback(3000*G, 1)));

%% Item 5 - Diagrama de blocos e comportamento em malha aberta e fechada
% K escolhido pelo amortecimento desejado (sem tentativa e erro):
% desprezando o polo rápido em -a, G(s) ~ (kG/a)/[s(s+am)].
% Malha fechada: s^2 + am*s + (kG/a)*K = s^2 + 2*zeta*wn*s + wn^2
%   -> 2*zeta*wn = am  e  wn^2 = (kG/a)*K  ->  K = (am/(2*zeta))^2/(kG/a)
fprintf('\n===== ITEM 5 =====\n');
k2 = kG/a;
zetas = [1.5 1 0.7 0.5];                     % super, crítico, sub, sub
Kaprox = (am./(2*zetas)).^2 / k2;
fprintf('Fórmula: K = %.2f / zeta^2\n', (am/2)^2/k2);
figure('Name','Item 5 - K escolhido pelo amortecimento'); hold on; grid on;
for i = 1:numel(zetas)
    T5 = feedback(Kaprox(i)*G, 1);
    step(T5, 25);
    [wn5, z5, p5] = damp(T5);
    [~, j] = min(abs(real(p5)));                 % polo mais lento (dominante)
    info5 = stepinfo(T5);
    fprintf('zeta desejado = %.1f -> K = %.1f ; zeta obtido (3a ordem) = %.3f ; wn = %.3f ; Mp = %.1f %% ; ts = %.2f s\n', ...
        zetas(i), Kaprox(i), z5(j), wn5(j), info5.Overshoot, info5.SettlingTime);
end
legend(compose('K = %.1f (\\zeta = %.1f)', [Kaprox; zetas]'), 'Location','southeast'); hold off;
title('Item 5 - Malha fechada com K escolhido pelo amortecimento');
figure('Name','Item 5 - Lugar das raízes'); rlocus(G); axis([-2.2 0.6 -15 15]); grid on;
title('Item 5 - Lugar das raízes (K = 10,9 no ponto de saída do eixo real)');
if usarSimulink
    criarDiagramas();   % cria antena_malha_aberta e antena_malha_fechada_pid
    fprintf('Diagramas de blocos criados no Simulink.\n');
end

%% Item 6 - Ziegler-Nichols (2º método, ganho crítico)
fprintf('\n===== ITEM 6 =====\n');
KpZ = 0.6*Kcr; TiZ = 0.5*Pcr; TdZ = 0.125*Pcr;
Czn = pid(KpZ, KpZ/TiZ, KpZ*TdZ);            % PID ideal
Tzn = feedback(Czn*G, 1);
fprintf('Kp = %.1f ; Ti = %.4f s ; Td = %.4f s ; Ki = %.1f ; Kd = %.2f\n', ...
        KpZ, TiZ, TdZ, KpZ/TiZ, KpZ*TdZ);
CznF = pid(KpZ, KpZ/TiZ, KpZ*TdZ, TdZ/N);    % com filtro, para simular
TznF = feedback(CznF*G, 1);
infoZN = stepinfo(TznF);
fprintf('Sobressinal = %.1f %% ; tempo de pico = %.3f s ; acomodação (2%%) = %.2f s\n', ...
        infoZN.Overshoot, infoZN.PeakTime, infoZN.SettlingTime);
figure('Name','Item 6 - Ziegler-Nichols'); step(ref*TznF, 3); grid on;
title('Item 6 - Malha fechada com PID de Ziegler-Nichols');

%% Item 7 - Posição dos polos em malha fechada
fprintf('\n===== ITEM 7 =====\n');
disp('Polos em MF com Ziegler-Nichols (PID ideal):'); disp(pole(Tzn));
figure('Name','Item 7 - Polos em MF'); pzmap(Tzn); grid on;
title('Item 7 - Polos e zeros em malha fechada (Ziegler-Nichols)');

%% Item 8 - Outro método: ensaio do relé + regras de Tyreus-Luyben
fprintf('\n===== ITEM 8 =====\n');
d = 1;                                        % amplitude do relé (V)
if usarSimulink
    [Ku, Pu, aRele] = ensaioRele(d);
    fprintf('Ensaio do relé: amplitude a = %.3e V ; Pu = %.4f s ; Ku = 4d/(pi*a) = %.1f\n', aRele, Pu, Ku);
else
    Ku = 2365; Pu = 0.511;                    % valores medidos no relatório
    fprintf('Sem Simulink: usando Ku = %.0f e Pu = %.3f s do relatório\n', Ku, Pu);
end
KpT = Ku/2.2; TiT = 2.2*Pu; TdT = Pu/6.3;
fprintf('Tyreus-Luyben: Kp = %.1f ; Ti = %.4f s ; Td = %.4f s ; Ki = %.1f ; Kd = %.2f\n', ...
        KpT, TiT, TdT, KpT/TiT, KpT*TdT);
CtlF = pid(KpT, KpT/TiT, KpT*TdT, TdT/N);
TtlF = feedback(CtlF*G, 1);
infoTL = stepinfo(TtlF);
comparacao = table([infoZN.Overshoot; infoTL.Overshoot], [infoZN.RiseTime; infoTL.RiseTime], ...
    [infoZN.PeakTime; infoTL.PeakTime], [infoZN.SettlingTime; infoTL.SettlingTime], ...
    'VariableNames', {'Sobressinal_pct','Subida_s','Pico_s','Acomodacao_s'}, ...
    'RowNames', {'Ziegler-Nichols','Rele + Tyreus-Luyben'});
disp(comparacao);
figure('Name','Item 8 - Comparação');
step(ref*TznF, ref*TtlF, 3); grid on; legend('Ziegler-Nichols','Relé + Tyreus-Luyben');
title('Item 8 - Comparação das sintonias');

%% Item 9 - Controlador escolhido
fprintf('\n===== ITEM 9 =====\n');
Kp = 1075; Ki = 955.9; Kd = 87.2;            % relé + Tyreus-Luyben (relatório)
C  = pid(Kp, Ki, Kd);                        % PID ideal
fprintf('Controlador escolhido: Kp = %g ; Ki = %g 1/s ; Kd = %g s\n', Kp, Ki, Kd);
disp('Zeros do controlador:'); disp(roots([Kd Kp Ki]));

%% Item 10 - Saída e sinal de controle (PID e PI-D)
fprintf('\n===== ITEM 10 =====\n');
Tf = Kd/(Kp*N);                                  % filtro do derivativo
Cf = pid(Kp, Ki, Kd, Tf);                        % PID com filtro (derivativo sobre o erro)
Cr = pid(Kp, Ki);                                % PI-D: parte que age sobre a referência (sem D)
Cy = Cf;                                         % PI-D: parte que age sobre a saída (com D)

T_pid   = feedback(Cf*G, 1);                     % PID : theta_o/theta_i
Tu_pid  = Kpot * feedback(Cf, G);                % PID : U/theta_i (sinal de controle)
T_pid2  = minreal(Cr * feedback(G, Cy));         % PI-D: theta_o/theta_i
Tu_pid2 = minreal(Kpot * Cr * feedback(1, Cy*G));% PI-D: U/theta_i (sinal de controle)

[u1, t1] = step(ref*Tu_pid, 3);
[u2, t2] = step(ref*Tu_pid2, 3);
info1 = stepinfo(ref*T_pid);
info2 = stepinfo(ref*T_pid2);
fprintf('PID : sobressinal = %.1f %% ; acomodação = %.2f s ; pico de u = %.0f V\n', ...
        info1.Overshoot, info1.SettlingTime, max(abs(u1)));
fprintf('PI-D: sobressinal = %.1f %% ; acomodação = %.2f s ; pico de u = %.0f V\n', ...
        info2.Overshoot, info2.SettlingTime, max(abs(u2)));

figure('Name','Item 10 - Saída e sinal de controle');
subplot(2,1,1);
step(ref*T_pid, ref*T_pid2, 3); grid on; legend('PID','PI-D');
title('Item 10 - Saída \theta_o(t)'); ylabel('\theta_o (rad)');
subplot(2,1,2);
plot(t1, u1, t2, u2); grid on; ylim([-500 500]); legend('PID','PI-D');
title(sprintf('Item 10 - Sinal de controle u(t): pico %.0f V (PID) e %.0f V (PI-D)', ...
      max(abs(u1)), max(abs(u2))));
xlabel('Tempo (s)'); ylabel('u (V)');

%% Item 11 - Raízes, fator de amortecimento, frequência natural e tipo de amortecimento
fprintf('\n===== ITEM 11 =====\n');
Tideal = feedback(C*G, 1);                   % PID ideal, como no relatório
damp(Tideal);
p  = pole(Tideal);
pc = p(imag(p) > 0);
[~, i] = max(real(pc)); pd = pc(i);           % par dominante
zeta = -real(pd)/abs(pd); wn = abs(pd);
if zeta <= 0,     tipo = 'instável ou não amortecido';
elseif zeta < 1,  tipo = 'subamortecido';
elseif zeta == 1, tipo = 'criticamente amortecido';
else,             tipo = 'superamortecido';
end
fprintf('Par dominante: %.3f +/- j%.3f ; zeta = %.3f ; wn = %.3f rad/s ; wd = %.3f rad/s -> %s\n', ...
        real(pd), imag(pd), zeta, wn, imag(pd), tipo);

%% ===================== Funções auxiliares (Simulink) =====================
function criarDiagramas()
    opts = {'autorouting','on'};
    % Malha aberta
    mdl = 'antena_malha_aberta';
    if bdIsLoaded(mdl), close_system(mdl, 0); end
    new_system(mdl); open_system(mdl);
    add_block('simulink/Sources/Step', [mdl '/U_degrau_1V'], 'Time','0','Before','0','After','1','Position',[40 95 70 125]);
    add_block('simulink/Continuous/Transfer Fcn', [mdl '/Amplificador'], 'Numerator','[K1]','Denominator','[1 a]','Position',[120 90 210 130]);
    add_block('simulink/Continuous/Transfer Fcn', [mdl '/Motor_e_carga'], 'Numerator','[Km*Kg]','Denominator','[1 am 0]','Position',[260 90 370 130]);
    add_block('simulink/Sinks/Scope', [mdl '/theta_o'], 'Position',[430 95 460 125]);
    add_line(mdl,'U_degrau_1V/1','Amplificador/1',opts{:});
    add_line(mdl,'Amplificador/1','Motor_e_carga/1',opts{:});
    add_line(mdl,'Motor_e_carga/1','theta_o/1',opts{:});
    set_param(mdl,'StopTime','10'); save_system(mdl);
    % Malha fechada com PID (usa Kp, Ki, Kd e Nf do workspace)
    mdl = 'antena_malha_fechada_pid';
    if bdIsLoaded(mdl), close_system(mdl, 0); end
    new_system(mdl); open_system(mdl);
    add_block('simulink/Sources/Step', [mdl '/theta_i'], 'Time','0','Before','0','After','1','Position',[30 95 60 125]);
    add_block('simulink/Math Operations/Gain', [mdl '/Kpot_entrada'], 'Gain','Kpot','Position',[100 95 150 125]);
    add_block('simulink/Math Operations/Sum', [mdl '/Soma'], 'Inputs','|+-','IconShape','round','Position',[190 100 210 120]);
    add_block('simulink/Continuous/PID Controller', [mdl '/PID'], 'P','1075','I','955.9','D','87.2','N','1075*10/87.2','Position',[250 90 320 130]);
    add_block('simulink/Continuous/Transfer Fcn', [mdl '/Amplificador'], 'Numerator','[K1]','Denominator','[1 a]','Position',[370 90 460 130]);
    add_block('simulink/Continuous/Transfer Fcn', [mdl '/Motor_e_carga'], 'Numerator','[Km*Kg]','Denominator','[1 am 0]','Position',[510 90 620 130]);
    add_block('simulink/Sinks/Scope', [mdl '/theta_o'], 'Position',[700 95 730 125]);
    add_block('simulink/Math Operations/Gain', [mdl '/Kpot_realimentacao'], 'Gain','Kpot','Orientation','left','Position',[400 190 450 220]);
    add_block('simulink/Sinks/Scope', [mdl '/u_sinal_de_controle'], 'Position',[400 20 430 50]);
    add_line(mdl,'theta_i/1','Kpot_entrada/1',opts{:});
    add_line(mdl,'Kpot_entrada/1','Soma/1',opts{:});
    add_line(mdl,'Soma/1','PID/1',opts{:});
    add_line(mdl,'PID/1','Amplificador/1',opts{:});
    add_line(mdl,'PID/1','u_sinal_de_controle/1',opts{:});
    add_line(mdl,'Amplificador/1','Motor_e_carga/1',opts{:});
    add_line(mdl,'Motor_e_carga/1','theta_o/1',opts{:});
    add_line(mdl,'Motor_e_carga/1','Kpot_realimentacao/1',opts{:});
    add_line(mdl,'Kpot_realimentacao/1','Soma/2',opts{:});
    set_param(mdl,'StopTime','3','MaxStep','1e-4'); save_system(mdl);
end

function [Ku, Pu, amp] = ensaioRele(d)
    % Malha fechada com um relé ±d no lugar do controlador e referência zero.
    % Mede a amplitude e o período do ciclo-limite da tensão medida Kpot*theta_o.
    mdl = 'antena_ensaio_rele';
    opts = {'autorouting','on'};
    if bdIsLoaded(mdl), close_system(mdl, 0); end
    new_system(mdl); open_system(mdl);
    add_block('simulink/Sources/Constant', [mdl '/Referencia_zero'], 'Value','0','Position',[30 95 60 125]);
    add_block('simulink/Math Operations/Sum', [mdl '/Soma'], 'Inputs','|+-','IconShape','round','Position',[110 100 130 120]);
    add_block('simulink/Discontinuities/Relay', [mdl '/Rele'], 'OnSwitchValue','1e-9','OffSwitchValue','-1e-9', ...
        'OnOutputValue',num2str(d),'OffOutputValue',num2str(-d),'Position',[170 90 230 130]);
    add_block('simulink/Continuous/Transfer Fcn', [mdl '/Amplificador'], 'Numerator','[K1]','Denominator','[1 a]','Position',[280 90 370 130]);
    add_block('simulink/Continuous/Transfer Fcn', [mdl '/Motor_e_carga'], 'Numerator','[Km*Kg]','Denominator','[1 am 0]','Position',[420 90 530 130]);
    add_block('simulink/Math Operations/Gain', [mdl '/Kpot'], 'Gain','Kpot','Position',[580 95 630 125]);
    add_block('simulink/Sinks/To Workspace', [mdl '/y_rele'], 'VariableName','y_rele','SaveFormat','Timeseries','Position',[690 95 750 125]);
    add_line(mdl,'Referencia_zero/1','Soma/1',opts{:});
    add_line(mdl,'Soma/1','Rele/1',opts{:});
    add_line(mdl,'Rele/1','Amplificador/1',opts{:});
    add_line(mdl,'Amplificador/1','Motor_e_carga/1',opts{:});
    add_line(mdl,'Motor_e_carga/1','Kpot/1',opts{:});
    add_line(mdl,'Kpot/1','y_rele/1',opts{:});
    add_line(mdl,'Kpot/1','Soma/2',opts{:});
    set_param(mdl,'StopTime','6','MaxStep','1e-4');
    save_system(mdl);
    out = sim(mdl, 'ReturnWorkspaceOutputs','on');
    ts = out.get('y_rele');
    t = ts.Time; y = squeeze(ts.Data);
    k = t > 3;                                % descarta o transitório
    t = t(k); y = y(k);
    amp = (max(y) - min(y))/2;
    m = mean(y);
    idx = find(y(1:end-1) < m & y(2:end) >= m);
    tc = t(idx) + (m - y(idx)).*(t(idx+1) - t(idx))./(y(idx+1) - y(idx));
    Pu = mean(diff(tc));
    Ku = 4*d/(pi*amp);
    figure('Name','Item 8 - Ensaio do relé');
    plot(out.get('y_rele').Time, squeeze(out.get('y_rele').Data)); grid on;
    title('Item 8 - Ensaio do relé (ciclo-limite)'); xlabel('Tempo (s)'); ylabel('K_{pot}\theta_o (V)');
end
