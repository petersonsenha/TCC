function tcc_pid_itae()
%==========================================================================
% TCC_PID_ITAE
%
% Sintonia automática de controlador PID utilizando minimização do índice
% ITAE (Integral of Time multiplied by Absolute Error) via Particle Swarm.
%
% Salve este arquivo como tcc.m e execute tcc_pid_itae no Command Window.
%
% Requisitos:
%   - Control System Toolbox
%   - Global Optimization Toolbox
%
% Autor: Peterson Francisco da Costa Senha (adaptado)
%==========================================================================

clc;
clear;
close all;

%% ========================================================================
% DEFINIÇÃO DA PLANTA
%==========================================================================
% Exemplo de motor CC aproximado por um sistema de primeira ordem:
%                K
% G(s) = -----------------
%         tau*s + 1
% Substituir pelos parâmetros identificados experimentalmente.
%% ========================================================================

K = 10;
tau = 0.2;

G = tf(K,[tau 1]);

disp('Planta utilizada:')
G

%% ========================================================================
% PROJETO INICIAL COM PIDTUNE
%==========================================================================
C0 = pidtune(G,'PID');

fprintf('\nPID inicial obtido pelo pidtune:\n');
fprintf('Kp = %.4f\n',C0.Kp);
fprintf('Ki = %.4f\n',C0.Ki);
fprintf('Kd = %.4f\n',C0.Kd);

%% ========================================================================
% PARÂMETROS DA SIMULAÇÃO
%==========================================================================
tfinal = 30;        % <<-- Ajustado para 30 segundos
N = 5000;
t = linspace(0,tfinal,N);

%% ========================================================================
% LIMITES DOS GANHOS PID
%==========================================================================
lb = [0 0 0];
ub = [100 100 20];

%% ========================================================================
% CONFIGURAÇÃO DO PSO
%==========================================================================
opts = optimoptions('particleswarm');
opts.Display = 'iter';
opts.SwarmSize = 60;
opts.MaxIterations = 100;
opts.FunctionTolerance = 1e-6;

fprintf('\n=============================================\n');
fprintf('Iniciando otimização por Particle Swarm...\n');
fprintf('=============================================\n');

tic
[xopt,fval,exitflag,output] = particleswarm( ...
    @(x) computeITAE(x,G,t), ...
    3, ...
    lb, ...
    ub, ...
    opts);
tempoOtimizacao = toc;

fprintf('\nTempo de otimização: %.2f segundos\n',tempoOtimizacao);

%% ========================================================================
% VEREDICTO DA OTIMIZAÇÃO (checa se os valores são plausíveis)
%==========================================================================
isFinite = all(isfinite(xopt));
withinBounds = all(xopt >= lb) && all(xopt <= ub);
atLowerBound = abs(xopt - lb) <= eps(max(1,abs(lb)));
atUpperBound = abs(xopt - ub) <= eps(max(1,abs(ub)));
hitLower = any(atLowerBound);
hitUpper = any(atUpperBound);
fvalFinite = isfinite(fval) && ~isnan(fval);

% Criar controlador com ganhos encontrados para checar estabilidade
Kp_test = xopt(1); Ki_test = xopt(2); Kd_test = xopt(3);
C_test = pid(Kp_test,Ki_test,Kd_test);
T_test = feedback(C_test * G, 1);
isStable = isstable(T_test);

% Critérios adicionais simples (ajuste conforme necessário)
fval_too_large = (abs(fval) > 1e10);

% Emite veredito
fprintf('\n========== VEREDICTO DA OTIMIZAÇÃO ==========\n');
if ~isFinite
    fprintf('Resultado inválido: algum ganho é NaN ou Inf.\n');
elseif ~fvalFinite
    fprintf('Resultado inválido: função objetivo não é finita (NaN/Inf).\n');
elseif fval_too_large
    fprintf('Resultado suspeito: valor da função objetivo muito grande (%.3g).\n', fval);
elseif ~withinBounds
    fprintf('Resultado fora dos limites especificados.\n');
elseif hitLower || hitUpper
    fprintf('Aviso: pelo menos um ganho alcançou um limite (pode indicar saturação de limites).\n');
elseif ~isStable
    fprintf('Resultado inválido: sistema em malha fechada é instável com os ganhos encontrados.\n');
else
    fprintf('Sucesso: PSO encontrou ganhos numéricos plausíveis dentro dos limites e com sistema estável.\n');
end
fprintf('Ganho encontrado: [Kp Ki Kd] = [%.6g %.6g %.6g]\n', xopt(1), xopt(2), xopt(3));
fprintf('Valor da função objetivo final = %.8g\n', fval);
fprintf('Estabilidade da malha fechada: %s\n', tern(isStable,'Estável','Instável'));
fprintf('Todos os ganhos finitos: %s\n', tern(isFinite,'Sim','Não'));
fprintf('Dentro dos limites: %s\n', tern(withinBounds,'Sim','Não'));
if hitLower || hitUpper
    fprintf('Detalhe: limites inferiores atingidos: %s\n', mat2str(atLowerBound));
    fprintf('Detalhe: limites superiores atingidos: %s\n', mat2str(atUpperBound));
end
fprintf('Exitflag do PSO: %d\n', exitflag);
fprintf('Output do PSO: iter=%d, funccount=%d\n', output.iterations, output.funccount);

%% ========================================================================
% GANHOS ENCONTRADOS
%==========================================================================
Kp = xopt(1);
Ki = xopt(2);
Kd = xopt(3);

fprintf('\n========== GANHOS OTIMIZADOS ==========\n');
fprintf('Kp = %.6f\n',Kp);
fprintf('Ki = %.6f\n',Ki);
fprintf('Kd = %.6f\n',Kd);

%% ========================================================================
% CONTROLADOR FINAL
%==========================================================================
C = pid(Kp,Ki,Kd);
T = feedback(C*G,1);

%% ========================================================================
% RESPOSTA AO DEGRAU
%==========================================================================
[y,tout] = step(T,t);
e = 1 - y;

%% ========================================================================
% CÁLCULO DOS ÍNDICES
%==========================================================================
ITAE = trapz(tout,tout.*abs(e));
IAE = trapz(tout,abs(e));
ISE = trapz(tout,e.^2);
ITSE = trapz(tout,tout.*e.^2);

%% ========================================================================
% INFORMAÇÕES TEMPORAIS
%==========================================================================
info = stepinfo(T);

fprintf('\n========== RESULTADOS ==========\n');
fprintf('Rise Time      = %.4f s\n',info.RiseTime);
fprintf('Settling Time  = %.4f s\n',info.SettlingTime);
fprintf('Overshoot      = %.4f %%\n',info.Overshoot);
fprintf('Peak           = %.4f\n',info.Peak);

fprintf('\n========== ÍNDICES ==========\n');
fprintf('ITAE = %.8f\n',ITAE);
fprintf('IAE  = %.8f\n',IAE);
fprintf('ISE  = %.8f\n',ISE);
fprintf('ITSE = %.8f\n',ITSE);

fprintf('Função objetivo final = %.8f\n',fval);

%% ========================================================================
% PLOT DA RESPOSTA
%==========================================================================
figure('Name','Resposta ao Degrau');
plot(tout,y,'LineWidth',2);
hold on;
plot(tout,ones(size(tout)),'k--','LineWidth',1.5);
grid on;
xlabel('Tempo (s)');
ylabel('Saída');
title('Resposta ao Degrau do Sistema Otimizado');
legend('Saída','Referência');

%% ========================================================================
% PLOT DO ERRO
%==========================================================================
figure('Name','Erro');
plot(tout,e,'LineWidth',2);
grid on;
xlabel('Tempo (s)');
ylabel('Erro');
title('Erro de Rastreamento');

%% ========================================================================
% PLOT DO CONTROLADOR
%==========================================================================
disp('Controlador PID encontrado:')
C

end

%% =========================================================================
% FUNÇÃO OBJETIVO
% =========================================================================
function J = computeITAE(x,G,t)

Kp = x(1);
Ki = x(2);
Kd = x(3);

% Criar controlador
C = pid(Kp,Ki,Kd);

% Malha fechada
T = feedback(C*G,1);

% Verificar estabilidade
if ~isstable(T)
    J = 1e12;
    return
end

% Simulação
try
    u = ones(size(t));
    y = lsim(T,u,t);
    e = 1 - y;

    % ITAE
    ITAE = trapz(t,t.*abs(e));

    % Penalização de overshoot
    info = stepinfo(T);
    overshootPenalty = 0;
    if info.Overshoot > 10
        overshootPenalty = 100*(info.Overshoot - 10)^2;
    end

    % Penalização de tempo de acomodação
    settlingPenalty = 0;
    if info.SettlingTime > 3
        settlingPenalty = 50*(info.SettlingTime - 3)^2;
    end

    % Função objetivo
    J = ITAE + overshootPenalty + settlingPenalty;

    if isnan(J) || isinf(J)
        J = 1e12;
    end

catch
    J = 1e12;
end

end

%% Função auxiliar tern para imprimir Sim/Não (local a nível de arquivo)
function out = tern(cond,a,b)
if cond, out = a; else out = b; end
end
