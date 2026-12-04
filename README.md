# Digital_Control_Prj
Codes implemented for projects in the Digital Control course at the University of Brasília (UnB).

## links for the videos recorded for the project:

> both the videos were recorded in portuguese

- video for the 1st half of the project (Prj 1): ["VidProjDig1"](https://www.youtube.com/watch?v=SV38nW7DeqE)
- video for the 2nd half of the project (Prj 2): ["CDig Prj 1 2026.2 - group 8"]() (<- add)

## fora do repo:
- relatório no [Overleaf](https://www.overleaf.com/read/drtrbckzskrj#70285b) (view only link)
- grupo para salvar os documentos que devem ser citados, no Zotero


## setup:

> obs: `toolchain-xtensa-esp-elf @ 15.2.0+20251204 (required: platformio/toolchain-xtensa-esp-elf @ 15.2.0+20251204)` => vs do GCC é a `15.2.0`

- instalar driver ;
- instalar ferramentas para a plataforma de desenvolvimento [**native**](https://docs.platformio.org/en/latest/platforms/native.html) (no Windows, por exemplo, instalar o [MSYS2](https://www.msys2.org/), seguindo seu guia de instalação);

> obs:
>
> - pra fazer o upload de um firmware para a esp32, pelo PlatformIO: assim que aparecer `Connecting....`, pressionar e segurar o botão `BOOT` da esp32 até que a conexão se estabeleça;

# valores de duty cycle pro prbs:

D- = 10283 -> 11480 
D+ = 14228 -> 15430

comando no matlab para gerar o sinal PRBS:
```
u = idinput(N, 'PRBS', [0 .01], [u_min u_max]);
u = idinput(31500, 'PRBS', [0 .01], [10283 14228]);
```

# Representação no Espaço de Estados

P2DZ do projeto 1 ($K_p = 0{,}0021229$ °C/contagem, $T_{p1} = 308{,}43$ s, $T_{p2} = 33{,}25$ s, $T_z = 253{,}29$ s, $T_d = 4{,}508$ s) na forma modal, discretizado por ZOH com $T_s = T_d/2 = 2{,}254$ s (`PRJ2_TS_S`); $y = T_C - T_a$ e $r = R - T_a$ em °C, $u$ em contagens do PWM de 16 bits. Matrizes e ganhos são calculados em [`sim/Prj2CDig/Prj2CDig_p1_projeto.m`](sim/Prj2CDig/Prj2CDig_p1_projeto.m), que gera as constantes `PRJ2_*` de [`include/prj2_ctrl_gains.h`](include/prj2_ctrl_gains.h); as equações rodam em `ctrl_step()` de [`src/main_prj2.cpp`](src/main_prj2.cpp) (idêntica em `main_prj2_triang.cpp` e `main_prj2_seq.cpp`).

**Planta** — $\Phi$ = `PRJ2_PHA[0..3][0..3]`, $\Gamma$ = `PRJ2_BO[0..3]`, $C\hat{x}$ = `z[3]`; $x_3$ e $x_4$ realizam o atraso de duas amostras:

```math
x[k+1] = \Phi\,x[k] + \Gamma\,u[k], \qquad y[k] = C\,x[k], \qquad
\Gamma = \begin{bmatrix} K_p \\ K_p \\ 0 \\ 0 \end{bmatrix}, \quad
C = \begin{bmatrix} 0 & 0 & 0 & 1 \end{bmatrix}
```

```math
\Phi = \begin{bmatrix} a_1 & 0 & 0 & 0 \\ 0 & a_2 & 0 & 0 \\ A_m(1 - a_1) & B_m(1 - a_2) & 0 & 0 \\ 0 & 0 & 1 & 0 \end{bmatrix}
= \begin{bmatrix} 0{,}99272 & 0 & 0 & 0 \\ 0 & 0{,}93446 & 0 & 0 \\ 0{,}0014590 & 0{,}052409 & 0 & 0 \\ 0 & 0 & 1 & 0 \end{bmatrix}
```

com $a_i = e^{-T_s/T_{pi}}$, $A_m = (T_z - T_{p1})/(T_{p2} - T_{p1}) = 0{,}20038$ e $B_m = 1 - A_m$.

**Controlador com canal I** — $K$ = `PRJ2_K`, $K_i$ = `PRJ2_KI`, $N_b$ = `PRJ2_NB`, $x_i$ = `ctrl.xi`, $\hat{x}$ = `ctrl.z[0..3]`, $u$ = `out.u`; $\Phi_I$ e $\Gamma_I$ só existem no projeto (`Aa` e `Ba`), e $x_i$ só integra se $U = u_s$ (anti-windup):

```math
\begin{bmatrix} x[k+1] \\ x_i[k+1] \end{bmatrix}
= \underbrace{\begin{bmatrix} \Phi & 0 \\ -C & 1 \end{bmatrix}}_{\Phi_I}
\begin{bmatrix} x[k] \\ x_i[k] \end{bmatrix}
+ \underbrace{\begin{bmatrix} \Gamma \\ 0 \end{bmatrix}}_{\Gamma_I} u[k]
+ \begin{bmatrix} 0 \\ 1 \end{bmatrix} r[k],
\qquad
u[k] = N_b\,r[k] + K_i\,x_i[k] - K\,\hat{x}[k]
```

```math
\det\!\Big(zI - \Phi_I + \Gamma_I \begin{bmatrix} K & -K_i \end{bmatrix}\Big) = z\,(z - p_1)(z - p_2)(z - p_3)(z - \bar{p}_3),
\qquad
N_b = \frac{K_i}{1 - p_1}
```

com $p_1 = e^{-T_s/45}$ (cancelado pelo zero de $N_b$), $p_2 = e^{-T_s/T_z}$ (sobre o zero do processo) e $p_3 = e^{T_s(-\zeta\omega_n + j\omega_n\sqrt{1 - \zeta^2})}$ ($\zeta = 0{,}5$, $\omega_n = 0{,}20$ rad/s):

```math
K = \begin{bmatrix} -5{,}5465 & -225{,}92 & 5367{,}8 & 68{,}716 \end{bmatrix}, \qquad K_i = 68{,}716, \qquad N_b = 1406{,}5
```

**Observador aumentado** pelo gerador de senoide em $\omega_0 = 0{,}0982$ rad/s — $\Phi_A$ = `PRJ2_PHA`, $\Gamma_A$ = `PRJ2_BO`, $L$ = `PRJ2_L`, $\hat{z}$ = `ctrl.z`, $W_e$ = `out.we` (`z[4]`), $U$ = `out.U`, $u_s$ = `out.us`:

```math
\Phi_A = \begin{bmatrix} \Phi & \Gamma\,[1~~0] \\ 0 & \Phi_s \end{bmatrix}, \quad
\Gamma_A = \begin{bmatrix} \Gamma \\ 0 \\ 0 \end{bmatrix}, \quad
C_A = \begin{bmatrix} C & 0 & 0 \end{bmatrix}, \quad
\Phi_s = \begin{bmatrix} 2\cos\omega_0 T_s & -1 \\ 1 & 0 \end{bmatrix} = \begin{bmatrix} 1{,}9512 & -1 \\ 1 & 0 \end{bmatrix}
```

```math
\hat{z}[k+1] = \Phi_A\,\hat{z}[k] + \Gamma_A\,u_s[k] + L\,\big(y[k] - C_A\,\hat{z}[k]\big), \qquad
\hat{z} = \begin{bmatrix} \hat{x} \\ \hat{x}_s \end{bmatrix}
```

```math
U[k] = u[k] - W_e[k], \qquad W_e = \hat{x}_{s1}, \qquad u_s[k] = \operatorname{sat}\big(U[k],\, 0,\, 65535\big)
```

```math
\det(zI - \Phi_A + L\,C_A) = \prod_{i=1}^{6} \big(z - e^{6 T_s \lambda_i}\big), \qquad
\lambda_i \in \Big\{ -\tfrac{1}{T_{p2}},\ -\tfrac{1}{T_z},\ -\tfrac{1}{T_{p1}},\ -\tfrac{25}{T_{p1}}(1 \pm j),\ -\tfrac{25}{T_{p1}} \Big\}
```

```math
L = \begin{bmatrix} 81{,}377 & 16{,}562 & 0{,}93624 & 0{,}66795 & 773{,}88 & 1117{,}5 \end{bmatrix}^T
```

No firmware, a entrada do observador é `out.us + out.we - st->z[4]`, que vale $u_s$ com ObsW ligado (`CTRL_OBS_W 1`).

