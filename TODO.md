> 14/08

- [x] add `.gitattributes` file
- [x] update `.gitignore`
- [x] colocar arquivos do aprender3

> 27/08

- [ ] atualizar arquivos .stl em misc/
- [ ] pedir print do modelo novo pro João

---

# Problemas na identificação (em `system_identification.m`) que o adolfo mencionou:

> 22/10

> identificação feita em `C:\Users\jhdel\Digital_Control_Prj\src\open_loop_test-prbs\prbs_response_2026-10-12T17-52-33.csv`

- mencionou que o fit (83,8%) ficou ruim

- [ ] dúvida: segundo adolfo, oscilação em torno do PO, vista na figura `src\closed_loop_test-pi\figures\cl_response_2026-10-20T14-58-40_const_W.fig` é por conta de erro de quantização...


- unificar gnds
    - [ ] pedir foto do circuito do Túlio
- tp1 (relacionado à temperatura ambiente) deve ser >> q tp2
- ta é correlacionado com y ([ ] ver foto tirada em 22/10) => ruído observado na curva de temperatura ambiente (que está maior do que deveria) influenciou na curva de `dT_C` (subtração de uma temperatura pela outra)

- [ ] verificar com Adolfo questão da faixa de temperatura lida na identificação

> obs: segundo o Adolfo, `Ts=Td/2` garante critério das 6-8 amostras dentro do período de subida.
>
> obs2: dados usados para a identificação foram medidos com atenuação de `ADC_2_5db`

- Adolfo também comentou que seria interessante mostrar todos os testes em malha fechada em um único gráfico. prompt:
```
mudar o teste da perturbação traingular para que o cooler, durante os primeiros instantes do teste, se mantenha apenas cte e, somente dps, venha a variar de forma traingular.
```

- [ ] medir tempo que o processo demora para resfriar de 65ºC até a T_a


---

* obs: Noites colocou faixa de valores típicos, apresentados no roteiro, no relatório:
```
Tp1 [200 – 400 s]
Tp2 [20 – 50 s]
Tz [Tp2 – Tp1]
```

* verificar se é possível verificar o efeito do Anti-WindUp, nos gráficos dos procedimentos experimentais (e se o anti-windup se quer estava ativo quando os testes foram executados -> creio que sim)
