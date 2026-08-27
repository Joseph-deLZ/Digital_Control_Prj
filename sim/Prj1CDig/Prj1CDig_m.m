% Prj1CDig_m
%
% Controle PI Anti-WindUp de Processo T�rmico
%
% @AB ENE/UnB Condrole Digital


%%%% [ ] TODO: VERIFICAR ALTERAÇÕES REALIZADAS SEMESTRE PASSADO NESSE ARQUIVO!


% resposta do processo t�rmico ao sinal PRBS
load ma31500

Ta=28;     % Temp. Ambiente - Entrada a ser medida em tempo-real

W=0;       % Perturba��o
Ts=1;       % Taxa de amostragem em s
PO = 55;  % Ponto de Opera��o em �C

Sat = 1024;  % Satura��o do Atuador

% Frequencia cooler Perturba��o senoidal
w0=0.06544984694979; % rad/s. Per�odo = 96 seg
AmpW0=0.02;
w0=0.09817477042468; % rad/s. Per�odo = 64 seg
AmpW0=AmpW0*.981/.654

%%%%%%%%%%%%%%%%%%%%
% Identifica��o dos Par�metros a partir dos Sinais Medidos
um=ma.signals(2).values;         N=length(um);
y=ma.signals(1).values;ym=y(:);
tm=0:length(um)-1;tm=tm';

transit=2000; % descarta transitorio de Tamb ao P.O.
ui=um(transit:length(um));yi=ym(transit:length(ym));
Ni=length(ui); tid=0:Ni-1;tid=tid';
uid=ui-mean(ui); yid=yi-mean(yi);

%%%% avaliar diferentes parti��es data/datav. Utilzar o modelo com melhor fitness!
% for i=1:19,
for i=6,    % Best fitness 94,97 %
    len_id=ceil((100-5*i)/100*length(uid));
    data=iddata(yid(1:len_id), uid(1:len_id), Ts);
    datav=iddata(yid(len_id:length(uid)), uid(len_id:length(uid)), Ts);
    
    delay=delayest(data);                               % Estima o atraso em amostras
    ge=procest(data,'P2DZ')                           % Estima Modelo inlcusive o Atraso
     
    figure(i)
    compare(datav,ge)
    h=get(ge)
    title(['[%Val, delay(k), ge.Td]: [',num2str([i*5, delay, ge.Td]) ']'])    
end

%%%%%%%%%%%%%%%%%%%%%%%

% Process model with transfer function:        
%               T(s)                 1+Tz*s                    
%   G(s) = ------ = Kp * -------------------------- * exp(-Td*s)
%               U(s)           (1+Tp1*s)(1+Tp2*s)             
%                                              
%                T(s)              (Tz*s+1)                    
%   Ga(s) = ------ =  -------------------------- * exp(-Td*s)
%                Ta(s)     (Tp1*s+1)(Tp2*s+1)     

%  P2DZ de refer�ncia: ganho, 2 polos, atraso e zero - s� para se familiarizar
% <<<<< Estes valores dever�o ser substitu�dos, por cada grupo >>>>>>>>>
%  substitu�dos
Kp=0.09078613274052; 
Tp1=352.9649296152092;
Tp2=48.86312641418012;
Tz=249.2256137163764;
Td=4.66250225154633;

h=get(ge);
%kp=h.Kp, tz=h.Tz; tp1=h.Tp1; tp2=h.Tp2; td=h.Td;
Kp=h.Kp, Tz=h.Tz; Tp1=h.Tp1; Tp2=h.Tp2; Td=h.Td;

% (Ka+Kt+Kw)*Ct = 1/Tp1 = 0.00283314

% Capacit�ncia t�rmica do processo.
Ct = 0.0002;

% (Ka+Kt+Kw) =14.1657
Ka = 1; 
Kw = 4;
Kt = 9.1657;

Kp2 =  1/(Kt*Ct*Tp1); % ajuste de ganho de T(s)/U(s)

% Fun��o de Transfer�ncia Modal  
% T(s)/Ta(s)  =      A/(Tp1.s +1) +      B/(Tp2.s+1)
% T(s)/U(s)  = Kp*A/(Tp1.s +1) + Kp*B/(Tp2.s+1)

Am = (Tz-Tp1)/(Tp2-Tp1);
Bm = 1 - Am;

% Controlador PI Cont�nuo - 
% Valores meramente ilustrativos p/ familiariza��o
KP=8/Kp; KI=4;

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Malha Aberta para identifica��o PRBS
open Termico_FP
sim Termico_FP

% Malha Fechada - Controle PI-AntiWindup
open Prj1CDig
sim Prj1CDig

%%%%%%%%%%%%%%%%%%%%%%%%%
% Projeto PI discreto
% ....
