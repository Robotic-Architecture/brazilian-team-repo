# Desafio 2 – Trajetória autônoma em malha aberta

> ⭐ *Faire marcher le robot le long d'une boucle prédéfinie, en autonome. Préciser l'approche utilisée.*
> Entrega: 14/12/2026.

**O essencial**, segundo o professor: mostrar que conseguimos **nos comunicar com o robô e fazê-lo andar sozinho**.
Nossa solução: percorrer o retângulo da sala com "anda reto / gira à esquerda", mais uma pequena correção para a
direita que compensa o desvio medido do robô. As medições (seção 5) já estão feitas e são os valores padrão do código.

Este documento explica **tudo** do desafio 2: o percurso, a abordagem, o código linha a linha, a calibração, o
procedimento no dia e os limites. A infraestrutura (Docker, ROS 2, tópicos) está em
[ARQUITETURA_ROS2.md](ARQUITETURA_ROS2.md).

---

## 1. O percurso

```
 y (cm)
 147 ┌──────────────────────────────────────────────┐   área: 200 × 147 cm
     │                                              │   (marcas 1-12 nas bordas: ArUco do desafio 3)
     │        (0,70) ◄─────────────────── (128,70)  │
     │          │                             ▲     │   retângulo a percorrer: 128 × 70 cm
     │          ▼                             │     │   sentido ANTI-HORÁRIO: só giros à esquerda
     │        (0,0) ──────────────────► (128,0)     │
     │        LARGADA, robô olhando para →          │
   0 └──────────────────────────────────────────────┘
     0                                            200 x (cm)
```

- Coordenadas do código em **metros**, com origem no canto de largada:
  `waypoints:='[0.0,0.0, 1.28,0.0, 1.28,0.70, 0.0,0.70]'`.
- Ponto de referência do robô: o **centro das costas** (marque com fita). É esse ponto que deve passar pelos cantos.
- Por que anti-horário (só à esquerda): o giro à esquerda é o movimento **mais repetível** que medimos
  (63,3 °/s ± 1 %); o da direita variou mais. E a pré-mira (seção 4) só precisa de um giro pequeno à direita no início.

---

## 2. A abordagem em 5 frases

1. A Raspberry Pi manda ao ESP32 comandos JSON pela serial; o ESP32 gera a marcha e move os 12 servos.
2. O firmware só sabe **andar reto** ou **girar no lugar**, sempre na mesma velocidade (sem curva, sem controle de
   velocidade): logo o retângulo vira uma sequência **anda – gira – anda – gira…**.
3. Sem sensor de posição (malha aberta), cada movimento é feito **por tempo**: `t = distância / v` e
   `t = ângulo / ω`, com `v` e `ω` **medidos** antes no chão (calibração).
4. O robô não anda reto: ele faz um **arco para a esquerda** (~12°/m). Compensamos **mirando um pouco para a direita**
   antes de cada reta, para que o arco termine no canto certo, e descontando o giro que sobra na curva seguinte.
5. Limite: o desvio muda de uma tentativa para outra (± 8°/m), e isso a malha aberta não corrige; é o papel do
   desafio 3 (posição pelos ArUco, malha fechada).

---

## 3. Caminho de um comando

```
open_loop_node.py ──/cmd_vel (Twist, 10 Hz)──► wavego_driver ──{"T":111,"FB":1,"LR":0}──► ESP32 ──► servos
   "andar 11,5 s"                               (driver_node.py + protocol.py)          UART 115200
```

| Arquivo | O que faz no desafio 2 |
|---|---|
| [`open_loop_node.py`](src/wavego_ros/wavego_ros/open_loop_node.py) | transforma o retângulo em passos com tempo e publica `/cmd_vel` |
| [`driver_node.py`](src/wavego_ros/wavego_ros/driver_node.py) | recebe `/cmd_vel`, envia o JSON pela serial, reenvia a cada 0,2 s, **para o robô** se nada chegar por 0,5 s |
| [`protocol.py`](src/wavego_ros/wavego_ros/protocol.py) | converte velocidade em `FB`/`LR` ∈ {−1, 0, 1} e monta o JSON |
| [`motion_tests.py`](src/wavego_ros/wavego_ros/motion_tests.py) | calibração: mede `v`, `ω` e o desvio |
| [`scripts/start_ros.sh`](scripts/start_ros.sh) | liga tudo no robô |

### O que o ESP32 entende

| JSON | Movimento |
|---|---|
| `{"T":111,"FB":1,"LR":0}` | anda para frente |
| `{"T":111,"FB":-1,"LR":0}` | anda para trás |
| `{"T":111,"FB":0,"LR":-1}` | gira no lugar para a **esquerda** (atenção: −1 = esquerda no firmware) |
| `{"T":111,"FB":0,"LR":1}` | gira no lugar para a direita |
| `{"T":111,"FB":0,"LR":0}` | para |

Em [`protocol.py`, `twist_to_fb_lr()`](src/wavego_ros/wavego_ros/protocol.py#L17): `linear.x > 0,05` vira `FB=1`;
`angular.z > 0,1` (convenção ROS: + = esquerda) vira `LR=−1`. O **valor** da velocidade não importa, só o sinal:
por isso o `open_loop` publica sempre `0,2 m/s` ou `±0,5 rad/s`, e o que controla a distância é o **tempo**.

---

## 4. O código do `open_loop_node.py`, passo a passo

### 4.1 `plan(waypoints)`: do retângulo para a lista de passos

Para cada lado, calcula a direção do próximo canto (`atan2`) e a diferença para a direção atual = giro a fazer.
Para o retângulo:

```
walk 1.28 → turn +90 → walk 0.70 → turn +90 → walk 1.28 → turn +90 → walk 0.70 → turn +90
```

(+ = esquerda.) O último giro deixa o robô na direção de largada, pronto para outra volta.

### 4.2 `compensate(...)`: o ajuste do desvio

**O problema.** Medimos que, mandando "andar reto", o robô **gira k = 11,8° a cada metro** para a esquerda
(ele anda em arco). Sem correção, depois do lado de 1,28 m ele está 15° virado e 8 cm à esquerda da linha, e a
curva de 90° seguinte parte de um ponto errado com o ângulo errado: os erros se acumulam a cada lado.

**A ideia (pré-mira).** Num arco de curvatura constante, a reta que liga o início ao fim (a *corda*) faz um ângulo de
**metade** do giro total com a direção inicial. Então:

```
antes de um lado de d metros:  gira  −k·d/2  (para a direita)  → a corda do arco aponta para o próximo canto
anda d metros                   → chega no canto, mas virado +k·d/2 (para a esquerda)
a curva seguinte                → desconta esses k·d/2 já girados
```

```
 SEM compensação: aponta para o canto, o arco sobe e termina acima dele (8 cm, virado 15°)

                                   ..--● chega aqui
                          ..--''
 largada ●──────────────────────────────● canto (alvo)

 COM pré-mira: aponta 7,5° para a direita; o arco desce e volta, terminando no canto (virado +7,5°)

 largada ●..                         ..● canto (alvo)
             ''--..______....--''
```

Para o retângulo (k = 11,76 °/m):

| Lado | Pré-mira (−k·d/2) | Giro já feito pelo arco (k·d) | Curva comandada |
|---|---|---|---|
| 1,28 m | −7,5° | +15,1° | |
| 0,70 m | −4,1° | +8,2° | |
| canto entre um lado de 1,28 m e um de 0,70 m | | | 90 − 7,5 (resto do arco) − 4,1 (pré-mira do próximo) = **78,4°** |

Sequência final (1 volta):

```
turn −7.5 → walk 1.28 → turn +78.4 → walk 0.70 → turn +78.4 → walk 1.28 → turn +78.4 → walk 0.70 → turn +85.9
```

- O primeiro `turn −7.5` é a pré-mira do primeiro lado; o último `+85.9` = 90 − 4,1 (sobra do último lado), deixa o
  robô na direção de largada.
- Com `laps:=2`, as voltas são compensadas juntas: entre uma volta e outra o giro também é 78,4°.
- Maior afastamento da linha reta no meio de um lado: k·d²/8 ≈ **4 cm** no lado de 1,28 m.
- Só o giro é compensado: o escorregamento de lado *sem* girar foi medido como ruído (−1,2 ± 3,3 cm/m, seção 5).

**O giro de 7,5° inicial** dura só ~0,13 s a 56 °/s, e pode não acontecer. Se ele não sair, coloque o robô já
**virado 7,5° para a direita** à mão e rode com `-p start_aimed:=true` (o programa pula esse giro e avisa no log).

### 4.3 `OpenLoop.__init__`: dos passos para tempos

Cada passo vira `(linear.x, angular.z, duração)`:

| Passo | Twist publicado | Duração |
|---|---|---|
| `walk d` | `linear.x = 0.2` | `d / v_forward` (1,28 m → 11,5 s; 0,70 m → 6,3 s) |
| `turn a > 0` | `angular.z = +0.5` | `a / w_left` (78,4° → 1,24 s) |
| `turn a < 0` | `angular.z = −0.5` | `−a / w_right` (7,5° → 0,13 s) |

Entre os passos há uma **pausa** de `pause = 0,5 s` (Twist zero): o robô para e assenta antes da manobra seguinte.
Uma volta leva ~45 s.

### 4.4 `tick()`: a execução

Um timer de 10 Hz: se o tempo do passo atual acabou, passa ao próximo; e publica sempre o Twist do passo atual.
Publicar continuamente é necessário porque o driver **para o robô** se não receber `/cmd_vel` por 0,5 s (segurança:
se o programa cair, o robô não sai andando). Resolução do tempo: 0,1 s (≈ 1 cm andando, ≈ 6° girando).

### 4.5 Parâmetros

| Parâmetro | Padrão | Significado |
|---|---|---|
| `waypoints` | retângulo da sala, 1,28 × 0,70 m | lista `x0, y0, x1, y1, …` em metros; o robô larga no 1º ponto olhando para o 2º |
| `v_forward` | 0.111 | m/s andando (medido) |
| `w_left`, `w_right` | 63.3, 56.3 | °/s girando (medidos) |
| `heading_drift_deg_per_m` | 11.76 | desvio compensado (+ = o robô curva para a esquerda); `0.0` = sem compensação |
| `start_aimed` | false | o robô já foi posicionado com a pré-mira inicial |
| `laps` | 1 | número de voltas |
| `pause` | 0.5 | s parado entre os passos |

---

## 5. Calibração (de onde vêm os números)

`motion_tests.py` faz o robô executar manobras de **tempo exato** e pergunta as medidas feitas com trena.

| Medida | Como é calculada | Valor (30/11, bateria ~6,9 V) |
|---|---|---|
| `v_forward` | distância / tempo | **0,111 m/s** (± 1 %) |
| `w_left` | ângulo / tempo (giro de 10 s) | **63,3 °/s** (± 1 %) |
| `w_right` | idem | **56,3 °/s** (2 tentativas, bateria caindo) |
| `heading_deg_per_m` | giro da seta das costas / distância | **+11,8 ± 8,1 °/m** |
| `slip_cm_per_m` | desvio lateral − parte explicada pelo giro (d·θ/2), por metro | −1,2 ± 3,3 cm/m (ruído: não corrigido) |

O desvio lateral que víamos (5–15 cm) vem quase todo do **giro**: girando θ ao longo de d, a ponta se afasta ~d·θ/2.

Por que o robô curva: as patas dianteira-direita e traseira-esquerda têm folga mecânica (o `diag_servos.py push`
mostrou que os servos seguram, < 1,2°; a folga está nas peças depois do eixo). Elas formam um mesmo par diagonal da
marcha trote, então um dos dois apoios empurra menos.

Dados brutos: [`resultados/`](resultados/).

---

## 6. Procedimento no dia

**0. Material:** bateria **carregada** (8,4 V cheia; não medir abaixo de 7,0 V: a 6,5 V a Raspberry reiniciou no
meio de um teste), fita, trena, celular para filmar de cima.

**1. Ligar** (notebook na mesma rede do robô, `iot` ou Wi-Fi `Brazilian`; se o nome falhar, use o IP da tela do robô):
```bash
ssh ws@br.local
~/wavego_ros2/start_ros.sh
cd ~/wavego_ros2 && docker cp open_loop_node.py wavego:/tmp/
R='docker exec -it wavego bash -c'
```

**2. Uma volta sem compensação e uma com** (compare a distância final até a largada):
```bash
$R "source /ws/install/setup.bash && cd /tmp && python3 open_loop_node.py --ros-args -p heading_drift_deg_per_m:=0.0"
$R "source /ws/install/setup.bash && cd /tmp && python3 open_loop_node.py"
```
Os valores padrão já são o retângulo da sala e as medidas de 30/11. `Ctrl+C` para na hora (o driver manda parar).

**3. (Opcional) Recalibrar no chão da sala**, se as curvas ou os lados saírem muito errados (~10 min):
```bash
cd ~/wavego_ros2 && docker cp motion_tests.py wavego:/tmp/
# um lado de 128 cm (1,28 / 0,111 = 11,5 s): meça distância, desvio lateral e giro da seta
$R "source /ws/install/setup.bash && cd /tmp && python3 motion_tests.py --tests forward --repeats 3 --duration 11.5 --output-dir /tmp/resultados"
# uma curva (1,24 s ≈ 78°): meça o ângulo girado
$R "source /ws/install/setup.bash && cd /tmp && python3 motion_tests.py --tests turn_left --repeats 3 --turn-duration 1.24 --output-dir /tmp/resultados"
```
No fim ele imprime o comando do `open_loop` com os valores novos.

**4. Ajuste fino** — um parâmetro por vez, uma volta por vez (ex.: `python3 open_loop_node.py --ros-args -p w_left:=60.0`):

| O que se vê | Mudar |
|---|---|
| curvas passam de 90° | aumentar `w_left` (o programa gira menos tempo) |
| curvas ficam curtas | diminuir `w_left` |
| os lados ainda puxam para a esquerda | aumentar `heading_drift_deg_per_m` |
| os lados puxam para a direita | diminuir `heading_drift_deg_per_m` |
| lados curtos / longos | diminuir / aumentar `v_forward` |
| o primeiro giro de 7,5° não acontece | posicionar à mão e `-p start_aimed:=true` |

**5. Guardar os resultados**:
```bash
docker cp wavego:/tmp/resultados ~/wavego_ros2/resultados_$(date +%Y%m%d)
```

---

## 7. O que esperar (simulação com os 5 desvios medidos)

| | Erro ao voltar à largada (5 casos) | Média |
|---|---|---|
| sem compensação | 11, 90, 70, 27, 56 cm | 51 cm |
| com compensação | 51, 49, 21, 32, 3 cm | **31 cm** |

A compensação acerta **a média** do desvio; o que sobra é a **variação** entre tentativas. A simulação não inclui
erros nas curvas: se elas saírem erradas, ajuste `w_left` (passo 4). O teste automático
`test_compensate_closes_the_rectangle` (em `src/wavego_ros/test/`) confere essa conta: com o desvio médio, o robô
simulado volta à largada.

## 8. Limitações (para a apresentação)

- **Sem realimentação**: qualquer escorregão, diferença de piso ou de bateria vira erro que se acumula.
- **Desvio variável** (± 8°/m entre tentativas), provavelmente pela folga mecânica das patas e pela posição em que as
  pernas param.
- **Bateria**: os giros ficam mais lentos com a bateria descarregando (58,5 → 54 °/s em poucos minutos).
- **Resolução do comando**: 0,1 s de tempo; o firmware só aceita −1/0/1 (sem velocidade intermediária).
- **Próximo passo** (desafio 3): medir a posição com a câmera e os ArUco das bordas e corrigir em tempo real.

## 9. Roteiro sugerido de slides

1. Objetivo e percurso (128 × 70 cm, anti-horário).
2. Arquitetura: notebook → ROS 2 no robô → driver → JSON/UART → ESP32 → servos.
3. Restrições do firmware: só reto ou giro, velocidade fixa → anda/gira por tempo.
4. Calibração: tabela da seção 5 (e o vídeo de um teste).
5. O desvio em arco e a pré-mira (desenho da seção 4.2).
6. Resultado: vídeo de uma volta sem e com compensação, erro final medido.
7. Limites e passagem para a malha fechada.
