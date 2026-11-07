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
