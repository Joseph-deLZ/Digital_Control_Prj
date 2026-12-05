# Apresentação: onde está cada coisa

Índice dos arquivos principais, na ordem da apresentação. Organização do repositório:

| Pasta | O que tem |
|---|---|
| [`src/`](src/) | só os firmwares da ESP32 (`main_*.cpp`); cada `env` do [`platformio.ini`](platformio.ini) compila um |
| [`ensaios/`](ensaios/) | uma pasta por etapa, numerada na ordem do projeto: o logger MATLAB, os dados (`csv/`) e os gráficos (`figures/`) |
| [`sim/`](sim/) | projeto e simulação em MATLAB/Simulink (`Prj1CDig/`, `Prj2CDig/`) |
| [`include/`](include/), [`lib/`](lib/) | ganhos do Prj2 gerados pelo projeto; bibliotecas do firmware |
| [`roteiros/`](roteiros/) | os roteiros do professor |

| Etapa | Pasta de ensaios | Firmware |
|---|---|---|
| 1. Instrumentação | [`ensaios/1_instrumentacao_pwm`](ensaios/1_instrumentacao_pwm/) | `main_pwm.cpp`, `main_pwm_manual.cpp` |
| 2. Identificação | [`ensaios/2_identificacao_prbs`](ensaios/2_identificacao_prbs/) | `main_prbs.cpp` |
| 3. Prj1: PI na placa | [`ensaios/3_prj1_pi`](ensaios/3_prj1_pi/) | `main.cpp` |
| 4. Prj2: amplitude do cooler | [`ensaios/4_prj2_amplitude_cooler`](ensaios/4_prj2_amplitude_cooler/) | `main_cooler_amp.cpp` |
| 5. Prj2: espaço de estados na placa | [`ensaios/5_prj2_espaco_estados`](ensaios/5_prj2_espaco_estados/) | `main_prj2.cpp`, `main_prj2_triang.cpp`, `main_prj2_seq.cpp` |

Nomes dos ensaios: `<projeto>_W<média>A<amplitude do cooler, %>[_observação]` (o tipo de ensaio é a pasta; a data de cada um está nas tabelas abaixo e no cabeçalho do CSV). `FINAL` marca o ensaio que vai para o relatório; `incompleto` são ensaios interrompidos, mantidos porque têm partes úteis; `_1`, `_2`, `_3` são repetições, em ordem cronológica. Ensaios novos, gravados pelos loggers, continuam saindo com a data no nome.

Roteiros do professor: [Prj1CDig.pdf](roteiros/Prj1CDig.pdf) · [Prj2CDig.pdf](roteiros/Prj2CDig.pdf) · relatório: Overleaf (link no [README](README.md))

---

## 1. Instrumentação e malha aberta

| O quê | Arquivo |
|---|---|
| Firmware: degraus de duty / duty manual | [`main_pwm.cpp`](src/main_pwm.cpp) (`pwm_test`), [`main_pwm_manual.cpp`](src/main_pwm_manual.cpp) (`pwm_manual_test`) |
| Logger | [`pwm_serial_logger.m`](ensaios/1_instrumentacao_pwm/pwm_serial_logger.m), [`pwm_manual_serial_logger.m`](ensaios/1_instrumentacao_pwm/pwm_manual_serial_logger.m) |
| Curva duty → temperatura | [`D-16b_to_Tc.pdf`](ensaios/1_instrumentacao_pwm/figures/D-16b_to_Tc.pdf) |
| Suporte do cooler (impressão 3D) | [`misc/`](misc/) |

## 2. Identificação (PRBS → P2DZ)

| O quê | Arquivo |
|---|---|
| Firmware PRBS | [`main_prbs.cpp`](src/main_prbs.cpp) (`prbs_test`) + [`lib/prbs`](lib/prbs/), sinal gerado por [`create_prbs_header.m`](ensaios/2_identificacao_prbs/create_prbs_header.m) |
| **Ensaio usado** (02/11) | [`FINAL_identificacao.csv`](ensaios/2_identificacao_prbs/csv/FINAL_identificacao.csv) · [`.fig`](ensaios/2_identificacao_prbs/figures/FINAL_identificacao.fig) |
| **Script de identificação** | [`system_identification_2026-11-02T19-12-58.m`](ensaios/2_identificacao_prbs/system_identification_2026-11-02T19-12-58.m) |
| Figuras do relatório | [`prbs_02-11.pdf`](ensaios/2_identificacao_prbs/figures/prbs_02-11.pdf), [`compare_02-11.pdf`](ensaios/2_identificacao_prbs/figures/compare_02-11.pdf) |

Modelo: Kp = 0,0021229 ºC/contagem, Tp1 = 308,43 s, Tp2 = 33,25 s, Tz = 253,29 s, Td = 4,508 s; fit 93,5 % (estimação), 92,7 % (validação). Os scripts de 12/10, 17/10 e 28/10 são tentativas anteriores.

## 3. Prj1: PI Anti-Windup

| Passo | Arquivo | Resultado |
|---|---|---|
| 4: PI contínuo pelo LGR | [`Prj1CDig_p4_sisotool.m`](sim/Prj1CDig/Prj1CDig_p4_sisotool.m), [`p4b_compara.m`](sim/Prj1CDig/Prj1CDig_p4b_compara.m) · [`fig_lgr_continuo.png`](sim/Prj1CDig/results/fig_lgr_continuo.png), [`p4b_comparacao.png`](sim/Prj1CDig/results/p4b_comparacao.png) | KP = 1550, z = 0,06 → Mp 18,8 %, ts 61 s |
| 5: Simulink com Anti-Windup | [`Prj1CDig_p5_simulink.m`](sim/Prj1CDig/Prj1CDig_p5_simulink.m) + [`Prj1CDig.slx`](sim/Prj1CDig/Prj1CDig.slx) · [`p5_antiwindup.png`](sim/Prj1CDig/results/p5_antiwindup.png) | pico na partida 74 → 59 ºC com AW |
| 6–7: PI discreto (ZOH) | [`Prj1CDig_p6_sisotool_discreto.m`](sim/Prj1CDig/Prj1CDig_p6_sisotool_discreto.m), [`p7_simulink_discreto.m`](sim/Prj1CDig/Prj1CDig_p7_simulink_discreto.m) + [`Prj1CDig_d.slx`](sim/Prj1CDig/Prj1CDig_d.slx) · [`fig_lgr_discreto.png`](sim/Prj1CDig/results/fig_lgr_discreto.png), [`p7_continuo_x_discreto.png`](sim/Prj1CDig/results/p7_continuo_x_discreto.png) | Mp 18,7 % |
| Firmware do PI | [`main.cpp`](src/main.cpp) (`esp32doit-devkit-v1`), logger [`cl_serial_logger.m`](ensaios/3_prj1_pi/cl_serial_logger.m) | |
| Ensaio do roteiro (23/10, cooler 50 ± 25) | [`roteiro_W50A25.pdf`](ensaios/3_prj1_pi/figures/roteiro_W50A25.pdf) | |
| Ensaios por modo do cooler (20–21/10) | `semW`, `constW`, `triangW` em [`3_prj1_pi/csv/`](ensaios/3_prj1_pi/csv/) | o PI não rejeita a triangular |
| PI final (03/12, KP = 1550, Ts = 2,254 s) | [`PIfinal_W50A25_incompleto.pdf`](ensaios/3_prj1_pi/figures/PIfinal_W50A25_incompleto.pdf) | parou em 2502 s |

## 4. Prj2: espaço de estados + observador de perturbações

| Passo | Arquivo | Resultado |
|---|---|---|
| Modelo do professor | [`Prj2CDig_m.m`](sim/Prj2CDig/Prj2CDig_m.m), [`Prj2CDig.slx`](sim/Prj2CDig/Prj2CDig.slx) | |
| **Projeto** (ZOH, Ackermann, observador; gera os ganhos) | [`Prj2CDig_p1_projeto.m`](sim/Prj2CDig/Prj2CDig_p1_projeto.m) → [`include/prj2_ctrl_gains.h`](include/prj2_ctrl_gains.h) | ζ = 0,5, ωn = 0,20 rad/s, polo de Nb em −1/45 s, observador 6×; nominal Mp 16,4 %, Tr 9,0 s, ts 31,6 s |
| **Simulação** (AW × ObsW, 4 casos) | [`Prj2CDig_p2_simulink.m`](sim/Prj2CDig/Prj2CDig_p2_simulink.m) + [`Prj2CDig_zoh.slx`](sim/Prj2CDig/Prj2CDig_zoh.slx) · [`p2_simulink.png`](sim/Prj2CDig/resultados/p2_simulink.png), [`p2_resultados.csv`](sim/Prj2CDig/resultados/p2_resultados.csv) | com AW e ObsW: Mp 16,6 %, Tr 8,1 s, ts 31,7 s, resíduo 0,05 ºC; sem ObsW: 5,8 ºC |
| Escolha de ζ, ωn, τ_nb (varredura, modelo com cooler) | [`Prj2CDig_p3_cooler.m`](sim/Prj2CDig/Prj2CDig_p3_cooler.m) | 282 projetos; nenhum < ~150 s no modelo com cooler |
| Diagrama de blocos | [`Prj2CDig_diagrama_de_blocos.jpeg`](sim/Prj2CDig/Prj2CDig_diagrama_de_blocos.jpeg) | |
| Amplitude do cooler (±1 ºC) | [`main_cooler_amp.cpp`](src/main_cooler_amp.cpp), [`cooler_amp_logger.m`](ensaios/4_prj2_amplitude_cooler/cooler_amp_logger.m) · [`W0_20a80.fig`](ensaios/4_prj2_amplitude_cooler/figures/W0_20a80.fig) | 50 ± 10 % move T em ~±1,2 ºC |
| Firmware do Prj2 | [`main_prj2.cpp`](src/main_prj2.cpp) (`prj2`); só a triangular: [`main_prj2_triang.cpp`](src/main_prj2_triang.cpp); sequência: [`main_prj2_seq.cpp`](src/main_prj2_seq.cpp) | |
| Loggers | [`prj2_serial_logger.m`](ensaios/5_prj2_espaco_estados/prj2_serial_logger.m) (ao vivo), [`plot_prj2_response.m`](ensaios/5_prj2_espaco_estados/plot_prj2_response.m) (replota um CSV, já aponta para o final), [`prj2_seq_logger.m`](ensaios/5_prj2_espaco_estados/prj2_seq_logger.m) | |
| **ENSAIO FINAL** (03/12, 50 ± 10) | [`FINAL_projFinal_W50A10.csv`](ensaios/5_prj2_espaco_estados/csv/FINAL_projFinal_W50A10.csv) · [`.fig`](ensaios/5_prj2_espaco_estados/figures/FINAL_projFinal_W50A10.fig) | Mp 13,8 %, Tp 27,1 s, Tr 11,3 s, **ts 144,3 s** (±0,5 ºC), ISE 2497, resíduo em ω0 0,11 ºC |
| Sequência noturna (03/12, 25 ± 5 e 50 ± 10, 2× cada) | [`csv/seq_2026-12-03T03-22-41/`](ensaios/5_prj2_espaco_estados/csv/seq_2026-12-03T03-22-41/) ([`resumo.csv`](ensaios/5_prj2_espaco_estados/csv/seq_2026-12-03T03-22-41/resumo.csv)) | 50 ± 10 repetível |
| Projeto inicial (28/11, ζ = 0,358, 50 ± 25) | [`projInicial_W50A25_ref.fig`](ensaios/5_prj2_espaco_estados/figures/projInicial_W50A25_ref.fig) | Mp 7 %, ts 194 s (±0,3 ºC) |

### Linha do tempo dos ensaios do Prj2 ([`5_prj2_espaco_estados/csv/`](ensaios/5_prj2_espaco_estados/csv/))

| Data | Nome | O que foi |
|---|---|---|
| 18/11, 25/11, 27/11 | `projInicial_W50A25_1`, `_2`, `_3` | projeto inicial (Ki = 43,7), cooler 50 ± 25 |
| 28/11 17h | `projInicial_W50A25_ref` | referência do relatório antigo e da validação do modelo ARX do p3 |
| 28/11 20h | `variacaoKi71_W50A25` | variação com Ki = 71 |
| 29/11 | `projInicial_W60A20` | cooler 60 ± 20 |
| 02/12 | `projFinal_W50A10_incompleto` | projeto final, parou em 3309 s |
| 03/12 01h | `projFinal_W35A5` | W0 baixo: deriva lenta, descartado |
| 03/12 03h | `seq_2026-12-03T03-22-41/` | sequência de 4 ensaios |
| **03/12 21h** | **`FINAL_projFinal_W50A10`** | **ensaio do relatório** |

### Por que o ts não atinge 100 s (resumo para a fala)

O calor retirado pelo cooler cresce com T − Ta, então o degrau de referência de 55 → 65 ºC induz um degrau de ~3,7 p.p. na perturbação. O ts medido vira o tempo de rejeição desse degrau, dominado pelo polo de 45 s que Nb cancela só no caminho r → y. Acelerá-lo exigiria ganhos maiores, mais ruído e menos robustez; adotou-se o compromisso do passo 9 do roteiro.

### Ensaios do PI ([`3_prj1_pi/csv/`](ensaios/3_prj1_pi/csv/))

| Data | Nome | O que foi |
|---|---|---|
| 20/10 | `semW` | sem cooler, 1 h |
| 20/10 | `constW` | cooler constante em 50 %, 1 h |
| 21/10 | `triangW` | cooler triangular 50 ± 25 % |
| 23/10 | `roteiro_W50A25` | linha do tempo do roteiro (sem, constante e triangular) |
| 27/10 | `verificacao_ruido` | verificação do ruído |
| 03/12 | `PIfinal_W50A25_incompleto` | PI final (KP = 1550, Ts = 2,254 s), parou em 2502 s |

### Ensaios de amplitude do cooler ([`4_prj2_amplitude_cooler/csv/`](ensaios/4_prj2_amplitude_cooler/csv/))

| Data | Nome | O que foi |
|---|---|---|
| 02/12 | `W0_20a80` | W0 de 20 a 80 %, amplitudes 5, 10 e 20 % |
