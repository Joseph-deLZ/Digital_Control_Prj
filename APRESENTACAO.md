# Apresentação: onde está cada coisa

Índice dos arquivos principais, na ordem da apresentação. Cada ensaio tem um firmware (`src/main_*.cpp`, escolhido pelo `env` do [`platformio.ini`](platformio.ini)) e um logger MATLAB que grava `csv/` e `figures/` na pasta do tipo de ensaio.

Nomes dos ensaios: `<tipo>_<data e hora>_<projeto>_W<média>A<amplitude do cooler, %>[_observação]`. `FINAL` marca o ensaio que vai para o relatório; `parcial` e `incompleto` são ensaios interrompidos.

Roteiros do professor: [Prj1CDig.pdf](docs/roteiros/Prj1CDig.pdf) · [Prj2CDig.pdf](docs/roteiros/Prj2CDig.pdf) · relatório: Overleaf (link no [README](README.md))

---

## 1. Instrumentação e malha aberta

| O quê | Arquivo |
|---|---|
| Firmware: degraus de duty / duty manual | [`main_pwm.cpp`](src/main_pwm.cpp) (`pwm_test`), [`main_pwm_manual.cpp`](src/main_pwm_manual.cpp) (`pwm_manual_test`) |
| Logger | [`pwm_serial_logger.m`](src/open_loop_test-pwm/pwm_serial_logger.m), [`pwm_manual_serial_logger.m`](src/open_loop_test-pwm/pwm_manual_serial_logger.m) |
| Curva duty → temperatura | [`D-16b_to_Tc.pdf`](src/open_loop_test-pwm/figures/D-16b_to_Tc.pdf) |
| Suporte do cooler (impressão 3D) | [`misc/`](misc/) |

## 2. Identificação (PRBS → P2DZ)

| O quê | Arquivo |
|---|---|
| Firmware PRBS | [`main_prbs.cpp`](src/main_prbs.cpp) (`prbs_test`) + [`lib/prbs`](lib/prbs/), sinal gerado por [`create_prbs_header.m`](src/open_loop_test-prbs/create_prbs_header.m) |
| **Ensaio usado** (02/11) | [`prbs_response_2026-11-02T19-12-58_FINAL_identificacao.csv`](src/open_loop_test-prbs/csv/prbs_response_2026-11-02T19-12-58_FINAL_identificacao.csv) · [`.fig`](src/open_loop_test-prbs/figures/prbs_response_2026-11-02T19-12-58_FINAL_identificacao.fig) |
| **Script de identificação** | [`system_identification_2026-11-02T19-12-58.m`](src/open_loop_test-prbs/system_identification_2026-11-02T19-12-58.m) |
| Figuras do relatório | [`prbs_02-11.pdf`](src/open_loop_test-prbs/figures/prbs_02-11.pdf), [`compare_02-11.pdf`](src/open_loop_test-prbs/figures/compare_02-11.pdf) |

Modelo: Kp = 0,0021229 ºC/contagem, Tp1 = 308,43 s, Tp2 = 33,25 s, Tz = 253,29 s, Td = 4,508 s; fit 93,5 % (estimação), 92,7 % (validação). Os scripts de 12/10, 17/10 e 28/10 são tentativas anteriores.

## 3. Prj1: PI Anti-Windup

| Passo | Arquivo | Resultado |
|---|---|---|
| 4: PI contínuo pelo LGR | [`Prj1CDig_p4_sisotool.m`](sim/Prj1CDig/Prj1CDig_p4_sisotool.m), [`p4b_compara.m`](sim/Prj1CDig/Prj1CDig_p4b_compara.m) · [`fig_lgr_continuo.png`](sim/Prj1CDig/results/fig_lgr_continuo.png), [`p4b_comparacao.png`](sim/Prj1CDig/results/p4b_comparacao.png) | KP = 1550, z = 0,06 → Mp 18,8 %, ts 61 s |
| 5: Simulink com Anti-Windup | [`Prj1CDig_p5_simulink.m`](sim/Prj1CDig/Prj1CDig_p5_simulink.m) + [`Prj1CDig.slx`](sim/Prj1CDig/Prj1CDig.slx) · [`p5_antiwindup.png`](sim/Prj1CDig/results/p5_antiwindup.png) | pico na partida 74 → 59 ºC com AW |
| 6–7: PI discreto (ZOH) | [`Prj1CDig_p6_sisotool_discreto.m`](sim/Prj1CDig/Prj1CDig_p6_sisotool_discreto.m), [`p7_simulink_discreto.m`](sim/Prj1CDig/Prj1CDig_p7_simulink_discreto.m) + [`Prj1CDig_d.slx`](sim/Prj1CDig/Prj1CDig_d.slx) · [`fig_lgr_discreto.png`](sim/Prj1CDig/results/fig_lgr_discreto.png), [`p7_continuo_x_discreto.png`](sim/Prj1CDig/results/p7_continuo_x_discreto.png) | Mp 18,7 % |
| Firmware do PI | [`main.cpp`](src/main.cpp) (`esp32doit-devkit-v1`), logger [`cl_serial_logger.m`](src/closed_loop_test-pi/cl_serial_logger.m) | |
| Ensaio do roteiro (23/10, cooler 50 ± 25) | [`cl_response_2026-10-23T17-40-53_roteiro_W50A25.pdf`](src/closed_loop_test-pi/figures/cl_response_2026-10-23T17-40-53_roteiro_W50A25.pdf) | |
| Ensaios por modo do cooler (20–21/10) | `_without_W`, `_const_W`, `_triang_W` em [`closed_loop_test-pi/csv/`](src/closed_loop_test-pi/csv/) | o PI não rejeita a triangular |
| PI final (03/12, KP = 1550, Ts = 2,254 s) | [`cl_response_2026-12-03T12-16-46_PIfinal_W50A25_incompleto.pdf`](src/closed_loop_test-pi/figures/cl_response_2026-12-03T12-16-46_PIfinal_W50A25_incompleto.pdf) | parou em 2502 s |

## 4. Prj2: espaço de estados + observador de perturbações

| Passo | Arquivo | Resultado |
|---|---|---|
| Modelo do professor | [`Prj2CDig_m.m`](sim/Prj2CDig/Prj2CDig_m.m), [`Prj2CDig.slx`](sim/Prj2CDig/Prj2CDig.slx) | |
| **Projeto** (ZOH, Ackermann, observador; gera os ganhos) | [`Prj2CDig_p1_projeto.m`](sim/Prj2CDig/Prj2CDig_p1_projeto.m) → [`include/prj2_ctrl_gains.h`](include/prj2_ctrl_gains.h) | ζ = 0,5, ωn = 0,20 rad/s, polo de Nb em −1/45 s, observador 6×; nominal Mp 16,4 %, Tr 9,0 s, ts 31,6 s |
| **Simulação** (AW × ObsW, 4 casos) | [`Prj2CDig_p2_simulink.m`](sim/Prj2CDig/Prj2CDig_p2_simulink.m) + [`Prj2CDig_zoh.slx`](sim/Prj2CDig/Prj2CDig_zoh.slx) · [`p2_simulink.png`](sim/Prj2CDig/resultados/p2_simulink.png), [`p2_resultados.csv`](sim/Prj2CDig/resultados/p2_resultados.csv) | com AW e ObsW: Mp 16,6 %, Tr 8,1 s, ts 31,7 s, resíduo 0,05 ºC; sem ObsW: 5,8 ºC |
| Escolha de ζ, ωn, τ_nb (varredura, modelo com cooler) | [`Prj2CDig_p3_cooler.m`](sim/Prj2CDig/Prj2CDig_p3_cooler.m) | 282 projetos; nenhum < ~150 s no modelo com cooler |
| Diagrama de blocos | [`Prj2CDig_diagrama_de_blocos.jpeg`](sim/Prj2CDig/Prj2CDig_diagrama_de_blocos.jpeg) | |
| Amplitude do cooler (±1 ºC) | [`main_cooler_amp.cpp`](src/main_cooler_amp.cpp), [`cooler_amp_logger.m`](src/open_loop_test-cooler/cooler_amp_logger.m) · [`cooler_amp_2026-12-02T22-26-47_W0_20a80.fig`](src/open_loop_test-cooler/figures/cooler_amp_2026-12-02T22-26-47_W0_20a80.fig) | 50 ± 10 % move T em ~±1,2 ºC |
| Firmware do Prj2 | [`main_prj2.cpp`](src/main_prj2.cpp) (`prj2`); só a triangular: [`main_prj2_triang.cpp`](src/main_prj2_triang.cpp); sequência: [`main_prj2_seq.cpp`](src/main_prj2_seq.cpp) | |
| Loggers | [`prj2_serial_logger.m`](src/closed_loop_test-ss/prj2_serial_logger.m) (ao vivo), [`plot_prj2_response.m`](src/closed_loop_test-ss/plot_prj2_response.m) (replota um CSV, já aponta para o final), [`prj2_seq_logger.m`](src/closed_loop_test-ss/prj2_seq_logger.m) | |
| **ENSAIO FINAL** (03/12, 50 ± 10) | [`prj2_response_2026-12-03T21-07-40_FINAL_projFinal_W50A10.csv`](src/closed_loop_test-ss/csv/prj2_response_2026-12-03T21-07-40_FINAL_projFinal_W50A10.csv) · [`.fig`](src/closed_loop_test-ss/figures/prj2_response_2026-12-03T21-07-40_FINAL_projFinal_W50A10.fig) | Mp 13,8 %, Tp 27,1 s, Tr 11,3 s, **ts 144,3 s** (±0,5 ºC), ISE 2497, resíduo em ω0 0,11 ºC |
| Sequência noturna (03/12, 25 ± 5 e 50 ± 10, 2× cada) | [`csv/seq_2026-12-03T03-22-41/`](src/closed_loop_test-ss/csv/seq_2026-12-03T03-22-41/) ([`resumo.csv`](src/closed_loop_test-ss/csv/seq_2026-12-03T03-22-41/resumo.csv)) | 50 ± 10 repetível |
| Projeto inicial (28/11, ζ = 0,358, 50 ± 25) | [`prj2_response_2026-11-28T17-13-17_projInicial_W50A25_ref.fig`](src/closed_loop_test-ss/figures/prj2_response_2026-11-28T17-13-17_projInicial_W50A25_ref.fig) | Mp 7 %, ts 194 s (±0,3 ºC) |

### Linha do tempo dos ensaios do Prj2 ([`closed_loop_test-ss/csv/`](src/closed_loop_test-ss/csv/))

| Data | Sufixo | O que foi |
|---|---|---|
| 18/11, 25/11, 27/11 | `projInicial_W50A25` | projeto inicial (Ki = 43,7), cooler 50 ± 25 |
| 25–27/11 | `triang_W50A25_parcial` | só a fase triangular (`prj2_triang`), interrompidos |
| 28/11 17h | `projInicial_W50A25_ref` | referência do relatório antigo e da validação do modelo ARX do p3 |
| 28/11 20h | `variacaoKi71_W50A25` | variação com Ki = 71 |
| 29/11 | `projInicial_W60A20` | cooler 60 ± 20 |
| 02/12 | `projFinal_W50A10_incompleto` | projeto final, parou em 3309 s |
| 03/12 01h | `projFinal_W35A5` | W0 baixo: deriva lenta, descartado |
| 03/12 03h | `seq_2026-12-03T03-22-41/` | sequência de 4 ensaios (as partidas abortadas estão em `_descartados/`) |
| **03/12 21h** | **`FINAL_projFinal_W50A10`** | **ensaio do relatório** |

### Por que o ts não atinge 100 s (resumo para a fala)

O calor retirado pelo cooler cresce com T − Ta, então o degrau de referência de 55 → 65 ºC induz um degrau de ~3,7 p.p. na perturbação. O ts medido vira o tempo de rejeição desse degrau, dominado pelo polo de 45 s que Nb cancela só no caminho r → y. Acelerá-lo exigiria ganhos maiores, mais ruído e menos robustez; adotou-se o compromisso do passo 9 do roteiro.
