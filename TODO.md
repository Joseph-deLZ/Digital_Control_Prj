#### 14/08

- [x] add `.gitattributes` file
- [x] update `.gitignore`
- [x] colocar arquivos do aprender3

#### 27/08

- [ ] atualizar arquivos .stl em misc/
- [ ] pedir print do modelo novo pro João

#### 29/10



---

#### Problemas na identificação (em `system_identification.m`) que o adolfo mencionou:

> 22/10

> identificação feita em `C:\Users\jhdel\Digital_Control_Prj\src\open_loop_test-prbs\prbs_response_2026-10-12T17-52-33.csv`

- mencionou que o fit (83,8%) ficou ruim

- [ ] dúvida: segundo adolfo, oscilação em torno do PO, vista na figura `src\closed_loop_test-pi\figures\cl_response_2026-10-20T14-58-40_const_W.fig` é por conta de erro de quantização...


- [x] unificar gnds
    - [x] pedir foto do circuito do Túlio
- tp1 (relacionado à temperatura ambiente) deve ser >> q tp2
- ta é correlacionado com y ([ ] ver foto tirada em 22/10) => ruído observado na curva de temperatura ambiente (que está maior do que deveria) influenciou na curva de `dT_C` (subtração de uma temperatura pela outra)

- [ ] verificar com Adolfo questão da faixa de temperatura lida na identificação

> obs: segundo o Adolfo, `Ts=Td/2` garante critério das 6-8 amostras dentro do período de subida.
>
> obs2: dados usados para a identificação foram medidos com atenuação de `ADC_2_5db`

- Adolfo também comentou que seria interessante mostrar todos os testes em malha fechada em um único gráfico. - [x] mudar
- [ ] medir tempo que o processo demora para resfriar de 65ºC até a T_a


---

* obs: Noites colocou faixa de valores típicos, apresentados no roteiro, no relatório:
```
Tp1 [200 – 400 s]
Tp2 [20 – 50 s]
Tz [Tp2 – Tp1]
```

- [ ] verificar se é possível ver o efeito do Anti-WindUp, nos gráficos dos procedimentos experimentais (e se o anti-windup se quer estava ativo quando os testes foram executados -> creio que sim)

---
> 26/10

- [ ] para o novo gráfico dos testes, usar 2 eixos verticais: um de 16 bits de resolução, pro DC do pwm do atuador, e um de 12 bits ([ ] conferir!) para o DC do pwm da perturbação


---
> 27/10
- [x] mexer no circuito
    - unifiquei GNDs e coloquei lm35 de Ta na mesma protoboard do resto do experimento
- [ ] mexer no período do sinal de prbs


---
> 29/10
- [ ] inserir capacitor de 0,1 uF (= 100 nF), recomendado pelo datasheet do LM35 ("9 Power Supply Recommendations"), entre Vcc e GND 
```
0.1 uF  =  1E-1 * 1E-6  =  1E-7
100 nF  =  1E+2 * 1E-9  =  1E-7
```
> obs: Adolfo recomenda, inclusive, colocar um outro capacitor, de cerâmica (ou tântalo), para ajudar na atenuação de ruídos:
>
> - eletrolítico: segura a tensão por mais tempo => forneçe corrente de forma lenta
> - não eletrolítico: forneçe pouca corrente, de forma rápida
>
> salvo me engano, essa recomendação é válida tb para os filtros passa-baixa na saída dos lm35


- [ ] implementar o parâmetro de saturação do duty cycle nos firmwares que testam o sistema controlado
    - [ ] (para isso, ) criar teste que verifica o duty cycle "perigoso" para a carga resistiva (ou talvez até modificar um dos firmwares de teste do pwm)
    - [ ] verificar se valor de saturação, nos diagramas de blocos do Simulink, devem ser alterados para o nosso caso (por conta da escala de pwm)
