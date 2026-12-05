% Prj2CDig_m_v5
%
% Controle PI Anti-WindUp de Processo Térmico
%
% @AB ENE/UnB Condrole Digital

Ta=28;      % Temp. Ambiente - Entrada a ser medida em tempo-real
Tid=1;       % Taxa de amostragem da identificação em s
PO = 45;   % Ponto de Operação em ºC

% Frequencia cooler Perturbação senoidal
w0=0.06544984694979; % rad/s. Período = 96 seg
AmpW0=0.02;
w0=0.09817477042468; % rad/s. Período = 64 seg
AmpW0=AmpW0*.981/.654;

Sat=800;  % Resolução do PWM ou 12 V do aquecimento máximo


 % Condições iniciais (ou deixar 0).
xs1i=0; xii=0; xs2i=0; x1i=0; x2i=0; x1ei=0; x2ei=0;
xii=AmpW0;

%  P2DZ de referência: ganho, 2 polos, atraso e zero - só para se familiarizar
% <<<<<  Valores obtidos por identificação PRBS 8h30 >>>>>>>>>
Kp  = 0.0910;
Tp1= 311.0552;
Tp2= 41.6092;
Tz  = 202.7676;
Td  = 4.9020;

%%%%%%%%%%%%%%%%%%%%%%%
% Process model with transfer function:        
%                    1+Tz*s                    
%   G(s) = Kp * ------------------ * exp(-Td*s)
%               (1+Tp1*s)(1+Tp2*s)             
%                                              
%                T(s)              (Tz*s+1)                    
%   Ga(s) = ------ =  -------------------------- * exp(-Td*s)
%                Ta(s)     (Tp1*s+1)(Tp2*s+1)     


% Função de Transferência Modal (Diagonal)
% T(s)/Ta(s)  =      A/(Tp1.s +1) +      B/(Tp2.s+1)
% T(s)/U(s)  = Kp*A/(Tp1.s +1) + Kp*B/(Tp2.s+1)

Am = (Tz-Tp1)/(Tp2-Tp1);
Bm = 1 - Am;

%%%%%%%%%%%%%%%%%%%%%%%%%
% Projeto EE contínuo com canal PI
%ssd.A = [-1/Tp1 0; 0 -1/Tp2]; ssd.B = [Kp;Kp]; ssd.C=[A/Tp1 B/Tp2];ssd.D=0;

Ts=Td;          % Sampling Time = Process Delay
Ts=Td/2;       % split delay time

% Forma Modal (diagonal) + atraso
ssE=ss([1-Ts/Tp1 0 0 0; 0 1-Ts/Tp2 0 0; Am*Ts/Tp1 Bm*Ts/Tp2 0 0;0 0 1 0],[Kp;Kp;0;0],[0 0 0 1],0,Ts);
% figure(1),step(ssm,ssPD,ssD,ssE)

%Projeto K - Controlador
Aa=[ssE.A(1,:) 0
       ssE.A(2,:) 0
       ssE.A(3,:) 0
       ssE.A(4,:) 0
      -ssE.C     1];  %xi
Ba=[ssE.B; 0];
Ca=[ssE.C  0];

%Projeto K
p=[-4.6/Tp1, -1/Tz];      % Melhor opção -> colocar um pólo sobre o zero da FT!!
p=[-100/Tp1, -1/Tz];     % Muito rápido -> deve considerar SATURAÇÃO!!
p=[ -1/Tp2,-1/Tz, -50/Tp1-30i/Tp1, -50/Tp1+30i/Tp1];   % não funciona!!

% 1o polo cancelado pelo zero do PI, 2o polo cancelado pelo zero do processo
% Sobra dinâmica de 2a ordem 
pv=-25/Tp1*[1+1i,1-1i,1];        % Polinomio de Vyshnegradsky -> resposta sem sobrepasso 
p=[ -1/Tp2,-1/Tz, pv];
p=exp(Ts*p);
p(5)=[0];

Ka=acker(Aa,Ba,p);
Ki=-Ka(5); K=Ka(1:4);
% Nb=-Ki/p(1);      % (Nb + Ki s)/s    Nb s + Ki  -> s=-Ki/Nb =  Nb => -Ki/p  
Nb=-Ki/(p(1)-1); % Discreto

%%%%%%%%%%%%%%%%%%%%%%% 
% Observador aumentado - Senoide

% Gerador de senóide contínuo - sistema autônomo (sem entrada)
As=[0 1;
    -w0^2 0];
C=[1 0];
At=[0 1;            % Perturbação Triangular - 3a harmônica
    -9*w0^2 0];

% Gerador de senóide w0 discreto - Forma 2 (Gemini)
Phi=[2*cos(w0*Ts)   -1;
         1 0];
Pht=[2*cos(3*w0*Ts)   -1;
         1 0];

% step(ss(Phi, Gam, C,0, Ts))

% Phi aumentado discreto |zI - Phi + Gamma*K| |zI - Pha + LCa|
Pha=[ssE.A    ssE.B*C;
         zeros(2,4)   Phi];
Ba=[ssE.B;0;0]; Ca=[ssE.C 0 0];

% Phi aumentado discreto 3a harmôonica
% Ph3=[Pha           Ba*C;
%          zeros(2,6)     Pht];
% B3=[Ba;0;0]; C3=[Ca 0 0];


o = [-1/Tp2, -1/Tz, -1/Tp2, -1/Tp2, -1/Tp2, -1/Tp2, -1/Tp2, -1/Tp2];
o = [-1/Tp2, -1/Tz, -1/Tp2, -1/Tp2, -1/Tp2, -1/Tp2];

ov=-25/Tp1*[1+1i,1-1i,1];        % Polinomio de Vyshnegradsky -> resposta sem sobrepasso 
o=6*[ -1/Tp2,-1/Tz, -1/Tp1, ov]; % 5 x controller poles speed

% p(5)=[0];
% 
% o = 5*[-1/Tp2, -1/Tz, -1/Tp2, -1/Tp2, -5/Tp2, -15/Tp2];

o=exp(Ts*o);

L=acker(Pha',Ca',o)';
L=place(Pha',Ca',o)';

Lo = L(5:6);


open Prj2CDig_Obs
sim Prj2CDig_Obs
 
open Prj2CDig_EEPI
sim Prj2CDig_EEPI

open Prj2CDig

texto =['com Anti-WindUp, com ObsW'; ...
            'com Anti-WindUp, sem ObsW'; ...
            'sem Anti-WindUp; com ObsW'; ...
            'sem Anti-WindUp; sem ObsW'];

scopeConfig1=get_param('Prj2CDig/Prj2_Ta_W', 'ScopeConfiguration');
scopeConfig1.YLimits = [-25 35];
scopeConfig1.YLabel= 'Ta/ºC W/float';

scopeConfig2=get_param('Prj2CDig/Prj2CDig', 'ScopeConfiguration');
scopeConfig2.ActiveDisplay=1;
scopeConfig2.YLimits=[-400 1200];
scopeConfig2.YLabel= 'U, Us, We / float';

scopeConfig2=get_param('Prj2CDig/Prj2CDig', 'ScopeConfiguration');
scopeConfig2.ActiveDisplay=2;
scopeConfig2.YLimits=[PO-10 PO+10];
scopeConfig2.YLabel= 'R, Y /ºC';

ini=0;              % ini=1 -> 4 sims;    ini=0; % Quick = Only AW + Obs
for i=ini:-1:0
    for j=ini:-1:0
        scopeConfig2.Title= texto(2*i+j+1,:);
        set_param('Prj2CDig/Anti-WindUp', 'sw',int2str(i));
        set_param('Prj2CDig/ObsW', 'sw',int2str(j)); 
        sim Prj2CDig

        disp(['>> dbcont >> 4 simulações:  ', texto(2*i+j+1,:)])
        if (i==0 && j==0) break % Não precisa esperar na última iteração
        else keyboard
        end
    end
end
