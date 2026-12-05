#### coleta de 12/10 (meu quarto):
> `ensaios\2_identificacao_prbs\prbs_response_2026-10-12T17-52-33.csv`


setup:
- **notebook na tomada?:** sim
- **capacitor entre Vcc e GND:** --

ambiente:
- **Ta:** ~31 °C

firmware
- **D- (~55 ºC):** 11480
- **D+ (~65 ºC):** 15430

- **N (média móvel):**  50
- **período (média móvel):**  200 ms
- **atenuação:**  `ADC_2_5db`
- **banda passante do PRBS:**  `[0 1/100]`


> obs: média das N amostras foi realizada com divisão de inteiros, somando `READS_PER_SAMPLE / 2` como parâmetro de "correção de viés".


---
#### coleta de 28/10 (meu quarto):
> `ensaios\2_identificacao_prbs\prbs_response_2026-10-28T23-21-50.csv`


setup:
- **notebook na tomada?:** sim
- **capacitor entre Vcc e GND:** --

ambiente:
- **Ta:** ~29,5 °C

firmware
- **D- (~55 ºC):** 11580
- **D+ (~65 ºC):** 16300

- **N (média móvel):**  50
- **período (média móvel):**  200 ms
- **atenuação:**  `ADC_0db`
- **banda passante do PRBS:**  `[0 1/500]` (implementação do `prbs_levels_2.h`)
- **média:**  de `int`s, com `READS_PER_SAMPLE / 2`


---
#### coleta de 30/10 (mecajun):
> `ensaios\2_identificacao_prbs\csv\prbs_response_2026-10-30T23-06-40.csv`


setup:
- **notebook na tomada?:** sim
- **capacitor entre Vcc e GND?:** 0,1 uF

ambiente:
- **Ta:** ~28 °C

firmware
- **D- (~55 ºC):** 11500 (*2)
- **D+ (~65 ºC):** 16030

- **N (média móvel):**  50
- **período (média móvel):**  200 ms
- **atenuação:**  `ADC_0db`
- **banda passante do PRBS:**  `[0 1/500]`
- **média:**  de `int`s, com `READS_PER_SAMPLE / 2`


> obs: nick chegou 08:36
>
> *2: `prbs_levels_2.h` não foi gerado de forma automática pelo script, eu mudei os parâmetros na mão


---
#### coleta de 02/11 (LARA):
> ``


setup:
- **notebook na tomada?:** sim
- **capacitor entre Vcc e GND?:** 0,1 uF

ambiente:
- **Ta:** ~27,33 °C

firmware
- **D- (~55 ºC):** 11660
- **D+ (~65 ºC):** 16190

- **N (média móvel):**  50
- **período (média móvel):**  200 ms
- **atenuação:**  `ADC_0db`
- **banda passante do PRBS:**  `[0 1/500]`
- **média:**  em ponto flutuante (correta agr!)


---
#### coleta de --/-- (local):
> ``


setup:
- **notebook na tomada?:** 
- **capacitor entre Vcc e GND?:** 
- **:** 

ambiente:
- **Ta:** ~ °C

firmware
- **D- (~55 ºC):** 
- **D+ (~65 ºC):** 

- **N (média móvel):** 50
- **período (média móvel)*:** 
- **atenuação:** 
- **banda passante do PRBS(*2):** 
- **média:** 


---
> *1  período de tempo, dentro do `void loop()`, em que são lidas `READS_PER_SAMPLE` (50, até agr) amostras, cuja média é usada como o valor lido durante 1 ciclo do `loop()`.
>
> *2  parâmetro `Band`, esperado pela da função `idinput()`, do MATLAB.

