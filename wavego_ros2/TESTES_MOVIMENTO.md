# Testes de movimento do WAVEGO – guia para quem nunca mexeu no robô

Objetivo: medir **como o robô anda de verdade** (velocidade, giro, desvios) para programar os desafios.
O programa `motion_tests.py` faz o robô executar manobras com **tempo exato**; você mede no chão e digita os
valores; no fim ele calcula médias e salva tudo.

Duração: ~45 min para a série completa (preparação + 12 tentativas).

---

## 0. Antes de começar

**Material**
- O robô WAVEGO da equipe, com a **bateria carregada** (8,4 V cheia; o programa avisa abaixo de 7,0 V, e por volta
  de 6,5 V a Raspberry reinicia durante os giros).
- Um notebook com Wi-Fi (Linux, Mac ou Windows: só precisa de um terminal com `ssh`).
- **Fita adesiva** (de preferência colorida), **trena** de 3–5 m, uma caneta.
- Um **celular** para filmar de cima (ajuda muito a medir depois).
- Um espaço livre de **~4 m × 2 m**, de preferência no piso da sala onde serão os desafios.

**Dados de acesso** (pergunte à equipe):
- Rede: a `iot` da escola (robô em `172.19.147.202`, confira o IP na tela do robô) ou o Wi-Fi do robô
  `Brazilian` (robô em `192.168.50.5`), senha `<senha-wifi>`
- Usuário do robô: `ws`, senha: `<senha-ssh>`

**Segurança**
- O robô **para sozinho** se não receber comando por 0,5 s (proteção do programa).
- Para parar na hora: **Ctrl+C** no terminal. Em último caso, **levante o robô** do chão ou desligue o interruptor.
- Não deixe o robô perto de beiradas de mesa ou escadas.

---

## 1. Preparar o chão

Use um ponto de referência **no robô**: cole um pedaço de fita no **meio das costas**, com uma seta apontando para a
frente. Todas as medidas são feitas a partir desse ponto.

```
        Linha de largada                         marcas a cada 0,5 m
              │                                         │
   ───────────┼────┬────┬────┬────┬────┬────────────────┼──►  linha reta de 3 m (fita no chão)
              0   0,5   1   1,5   2   2,5   3 m
              ▲
         robô aqui, seta das costas sobre a linha
```

- **Linha reta de 3 m** no chão, com marcas a cada 0,5 m. Serve para frente, ré e para medir o desvio lateral.
- **Cruz de giro** em outro lugar: duas fitas de ~40 cm cruzadas em "+", com a ponta da frente marcada "0°".

```
                  0° (frente)
                     │
         270° ───────┼─────── 90°        robô centrado na cruz,
                     │                    seta das costas apontando para 0°
                   180°
```

---

## 2. Ligar o robô e o ROS 2

1. Ligue o robô (interruptor) e espere **~1 min**, até a tela do robô mostrar as informações.
2. Coloque o notebook na **mesma rede do robô**: a `iot` ou o Wi-Fi **`Brazilian`** (este fica sem internet).
3. Abra um terminal (no Windows: *PowerShell*) e entre no robô:
   ```bash
   ssh ws@br.local
   ```
   Se o nome não funcionar, use o IP: `172.19.147.202` na `iot` (confira na tela do robô), `192.168.50.5` no `Brazilian`.
   Na primeira vez, responda `yes`; depois digite a senha (ela não aparece enquanto você digita, é normal).
4. **No robô**, ligue o ROS 2:
   ```bash
   ~/wavego_ros2/start_ros.sh
   ```
   Deve aparecer, no fim, a linha `serial link to the ESP32 on /dev/ttyAMA0`. O robô **não se mexe** com isso.

---

## 3. Rodar os testes (dentro do robô)

Ainda no terminal do robô (depois do `ssh`):

```bash
cd ~/wavego_ros2
docker cp motion_tests.py wavego:/tmp/motion_tests.py
docker exec -it wavego bash -c "source /ws/install/setup.bash && cd /tmp && python3 motion_tests.py --output-dir /tmp/resultados"
```

O programa mostra `Robot found. Battery: 8.3 V` e começa a série padrão:

| Teste | O que o robô faz | Tentativas | Duração |
|---|---|---|---|
| `forward` | anda para frente | 3 | 5 s |
| `backward` | anda para trás | 3 | 5 s |
| `turn_left` | gira no lugar para a esquerda | 3 | 10 s |
| `turn_right` | gira no lugar para a direita | 3 | 10 s |

Em cada tentativa:
1. o programa pede para posicionar o robô → posicione e aperte **Enter**;
2. o robô faz a manobra e para;
3. o programa pede as medidas → digite e aperte **Enter** (deixe vazio e aperte Enter para pular uma medida);
4. `s` + Enter no lugar do Enter da largada pula o teste inteiro.

---

## 4. Como medir cada teste

### Frente (`forward`) e ré (`backward`)

Posição: seta das costas **sobre a linha de largada**, robô alinhado com a linha reta (de ré: costas viradas para a
linha, andando sobre ela).

| Pergunta | Como medir |
|---|---|
| `distance travelled (m)` | distância **ao longo da linha**, da largada até a projeção da fita das costas. Ex.: `0.62` |
| `lateral drift (cm, + = left)` | distância **perpendicular** da fita das costas até a linha. **Positivo** se o robô foi para a **esquerda dele**, negativo se foi para a direita. Ex.: `-4` |
| `heading change (deg, + = turned left)` | quanto a **seta das costas** girou em relação à linha: **positivo** se agora aponta para a **esquerda**. Ex.: `5`. Separa "o robô gira" de "o robô escorrega de lado" |

```
   largada                              posição final da fita
      │                                      ✚   ← fita das costas
      │                                      ¦ 4 cm (desvio)
   ───┼──────────────────────────────────────┴──────── linha reta
      0          distância percorrida = 0,62 m
```

### Giro à esquerda (`turn_left`) e à direita (`turn_right`)

Posição: robô **centrado na cruz**, seta das costas apontando para **0°**.

| Pergunta | Como medir |
|---|---|
| `angle turned (deg)` | ângulo **total** girado: conte as **voltas completas** (360° cada) e some o resto, olhando para onde a seta aponta no fim. Ex.: 1 volta + um quarto = `450` |
| `shift of the robot's center (cm)` | distância entre o **centro da cruz** e a **fita das costas** no fim. Ex.: `3` |

Dica: o resto da volta é a parte difícil. Se a seta terminou entre duas marcas, estime (ex.: entre 0° e 90°,
mais perto do 90° → `70`). Filmar de cima e conferir no vídeo dá muito mais precisão.

---

## 5. Resultados

No fim aparece um resumo, por exemplo:
```
forward     speed 0.111 ± 0.001 m/s (n=5) | drift +7.9 cm/m | heading +11.8 deg/m | slip -1.2 cm/m
turn_left   speed 63.333 ± 0.577 deg/s (n=3) | center shift 8.0 cm
```
- `speed`: velocidade média ± variação entre as tentativas (m/s andando, °/s girando).
- `drift`: quanto o robô sai da linha a cada metro.
- `heading`: quanto ele **gira** a cada metro andando (+ = para a esquerda): é o desvio que o desafio 2 compensa.
- `slip`: quanto ele escorrega de lado **sem** girar (o resto do `drift`); o nosso é ruído.
- `center shift`: quanto o robô "escorrega" ao girar no lugar.

Copie os arquivos para fora do container e depois para o notebook:
```bash
# no robô
docker cp wavego:/tmp/resultados ~/wavego_ros2/resultados_$(date +%Y%m%d)
exit
# no notebook (de volta ao seu terminal)
scp -r ws@br.local:~/wavego_ros2/resultados_* .
```
São gerados: `tests_*.csv` (todas as medidas), `summary_*.json` (médias) e `calibration_*.json`
(`v_forward`, `w_left`, `w_right`, `heading_drift_deg_per_m`, usados no desafio 2: ver [DEFI2.md](DEFI2.md)).
**Mande-os no grupo da equipe.**

---

## 6. Testes extras (opcionais)

Mesmo comando do passo 3, acrescentando opções no fim (depois de `--output-dir /tmp/resultados`):

| Para medir | Opções |
|---|---|
| Mais precisão (manobras longas) | `--tests forward --repeats 5 --duration 8` |
| As manobras exatas do desafio 2 | `--tests forward --duration 11.5` (um lado de 1,28 m) e `--tests turn_left --turn-duration 1.24` (uma curva) |
| Efeito da bateria | repita `--tests forward` no **fim** da sessão e compare a coluna `battery_v` |
| Outro piso | repita `forward` e `turn_left` no piso da sala do desafio |

---

## 6b. Diagnóstico dos servos (pernas bambas)

Mede a posição real dos 12 servos (encoders) enquanto você testa as pernas. Mesmo terminal do robô:
```bash
cd ~/wavego_ros2 && docker cp diag_servos.py wavego:/tmp/
docker exec -it wavego bash -c "source /ws/install/setup.bash && cd /tmp && python3 diag_servos.py push"
docker exec -it wavego bash -c "source /ws/install/setup.bash && cd /tmp && python3 diag_servos.py walk"
```
- **`push`**: robô parado; para cada pata, aperte Enter e **empurre-a de leve para o lado** (vai e volta), com a
  mesma força em todas. Leitura: `servo yields` = o **servo** cede (fraco/danificado);
  `servos hold` com a perna bamba = folga **mecânica** (parafuso do braço do servo, suporte, articulações).
- **`walk`**: o robô anda ~1 m; compara o movimento de cada servo entre as patas esquerda e direita.
  `<-- check` marca uma diferença grande (> 25 %).

## 6c. Usar as medidas no desafio 2

No fim, o `motion_tests` imprime o comando do `open_loop` com os valores medidos. Como usar e ajustar:
[DEFI2.md](DEFI2.md).

## 7. Ao terminar

```bash
~/wavego_ros2/start_ros.sh stop     # no robô: desliga o ROS 2
sudo poweroff                       # desliga o computador do robô; depois o interruptor
```
Se usou o Wi-Fi `Brazilian`, reconecte o notebook na rede normal (com internet). Coloque a bateria para carregar.

---

## 8. Problemas comuns

| Sintoma | O que fazer |
|---|---|
| `ssh: connect ... timed out` | o notebook está na mesma rede do robô? o robô terminou de ligar (tela acesa)? o IP mudou (veja a tela)? |
| `!! no subscriber on /cmd_vel` | o ROS 2 não está rodando no robô: `~/wavego_ros2/start_ros.sh` |
| `Error ... No such container: wavego` | mesma coisa: rode o `start_ros.sh` |
| `docker cp ... no such file: motion_tests.py` | o script não está no robô: peça para quem tem o projeto rodar o `deploy.sh` (ou copiar com `scp motion_tests.py ws@br.local:~/wavego_ros2/`) |
| Robô não se mexe, mas o programa roda | bateria fraca (< 7,0 V)? alguém mais está mandando comandos ao robô? |
| Conexão cai / robô reinicia no meio do teste | bateria fraca: a Raspberry reinicia (~6,5 V) com o esforço dos servos. Carregue (cheia = 8,4 V); meça só acima de 7,0 V |
| `Battery: ? V` | só aviso; o teste funciona, mas sem registrar a tensão |
| Robô treme ou cai de lado | pare (Ctrl+C), verifique se ele está em piso firme e plano |

---

### Alternativa: rodar do próprio notebook (para quem tem ROS 2 Jazzy no Ubuntu 24.04)

Em vez do passo 3, com o notebook na rede do robô e o ROS 2 ligado nele (na `iot`, configure também o
`ROS_STATIC_PEERS`: ver [ARQUITETURA_ROS2.md §7](ARQUITETURA_ROS2.md#7-rede-e-descoberta-dds)):
```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=42 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
python3 motion_tests.py
```
Os resultados ficam direto no notebook, mas os tempos sofrem um pouco com o atraso do Wi-Fi.
