# Arquitetura ROS 2 do WAVEGO Pro

Como o sistema do robô está montado hoje: hardware, processos, container, nós, tópicos, rede, câmera, compilação e
implantação. Para usar o robô no dia a dia: [README.md](README.md); para o desafio 2: [DEFI2.md](DEFI2.md).

---

## 1. Visão geral em camadas

```
┌─────────────────────────── NOTEBOOK (Ubuntu 24.04 + ROS 2 Jazzy, Wi-Fi "Brazilian") ───────────────────────────┐
│  teleop_twist_keyboard · rqt_image_view · ros2 topic/node · (futuro: nós de visão, desafio 3)                   │
└───────────────────────────────────────────────▲──────────────────────────────────────────────────────────────────┘
                                                │ DDS (UDP), ROS_DOMAIN_ID=42
┌───────────────────────────────────────────────┼──── RASPBERRY PI 5 (Raspberry Pi OS 64 bits) ───────────────────┐
│ host                                          │                                                                  │
│  start_ros.sh ──► para app.py da Waveshare, inicia camera_bridge.py, sobe o container                           │
│  camera_bridge.py (Picamera2) ── JPEG por TCP 127.0.0.1:8555 ──┐                                                │
│                                                                 │                                                │
│ ┌───────────────── container "wavego" (imagem wavego-ros:jazzy, rede do host) ─────────────────┐               │
│ │  wavego_driver  ◄── /cmd_vel /wavego/json /wavego/func                                        │               │
│ │        │        ──► /wavego/battery /wavego/feedback                                          │               │
│ │        │                                                                                      │               │
│ │  camera_bridge  ◄────────────────────────────────────────────┘  ──► /camera/image_raw/compressed              │
│ │                                                                                               │               │
│ │  sob demanda (docker exec): open_loop · motion_tests · diag_servos                            │               │
│ └────────┼──────────────────────────────────────────────────────────────────────────────────────┘               │
│          │ /dev/ttyAMA0, UART 115200, JSON por linha                                                             │
└──────────┼───────────────────────────────────────────────────────────────────────────────────────────────────────┘
┌──────────▼───────────────── ESP32 (firmware Waveshare, não alterado) ──────────────────┐
│  marcha (trote), cinemática das pernas, 12 servos seriais (bus), tensão da bateria     │
└─────────────────────────────────────────────────────────────────────────────────────────┘
```

Princípio: **só o `wavego_driver` fala com o hardware**. Todo o resto (desafios, testes, notebook) usa tópicos ROS.
Assim, um programa que funciona pelo notebook funciona igual dentro do robô, e trocar o driver não muda os desafios.

---

## 2. Hardware

| Peça | Papel |
|---|---|
| **ESP32** (placa de baixo) | executa o firmware da Waveshare: gera a marcha, controla os 12 servos (3 por pata: FORE e BACK movem a pata no plano, WAVE abre/fecha), lê a bateria |
| **Raspberry Pi 5** (placa de cima) | roda Linux, ROS 2 (em Docker) e a câmera; manda comandos ao ESP32 pela UART |
| **UART** | `/dev/ttyAMA0` no Pi 5, 115200 bauds, uma linha JSON por comando (`/dev/serial0` no Pi 5 é a UART de debug, não serve) |
| **Câmera CSI** | hoje a OV5647 original; prevista a IMX296 mono (global shutter) |
| **Bateria** | 2 células Li-ion: 8,4 V cheia; abaixo de ~6,5 V a Raspberry reinicia quando os servos puxam corrente |

Protocolo JSON usado (lido no firmware `BodyCtrl.cpp`/`main.cpp`):

| Comando | Efeito |
|---|---|
| `{"T":111,"FB":fb,"LR":lr}` | mover: FB, LR ∈ {−1, 0, 1}; LR = −1 gira à esquerda |
| `{"T":112,"func":n}` | 1 abaixar, 2 aperto de mão, 3 pulo, 4/5 equilíbrio on/off |
| `{"T":115,"delay","iterate"}` | ritmo da marcha |
| `{"T":116, ...10 chaves}` | geometria da marcha (altura, abertura das pernas…) — sempre as 10 chaves |
| `{"T":106}` | pede as posições dos 12 servos → resposta `{"T":-106,"fb":[...]}` |
| ESP32 → Pi: `{"T":1001,...,"v":8.1}` | mensagem periódica com a tensão da bateria |

---

## 3. Processos na Raspberry Pi

| Processo | Onde | Quem inicia | Observação |
|---|---|---|---|
| `app.py` (app Waveshare, web na porta 5000) | host | cron `@reboot` | usa a mesma serial: o `start_ros.sh` o encerra; volta no próximo boot |
| `camera_bridge.py` | host | `start_ros.sh` (se `CAMERA_BRIDGE=true`) | log em `~/wavego_ros2/camera_bridge.log` |
| container `wavego` | Docker | `start_ros.sh` → `docker compose up -d` | contém os nós ROS 2 |
| AccessPopup | host | sistema | conecta o robô à `iot` da escola (IP dado pela rede, hoje 172.19.147.202); se ela não estiver ao alcance, cria o Wi-Fi `Brazilian` (robô em 192.168.50.5). Nas duas redes o robô responde pelo nome `br.local` |

`start_ros.sh stop` derruba o container e a ponte da câmera.

---

## 4. O container

Definido por [`Dockerfile`](Dockerfile) + [`docker-compose.yml`](docker-compose.yml) + [`.env`](.env).

**Imagem** `wavego-ros:jazzy`:
1. base `ros:jazzy-ros-base`, **fixada por digest** (a mesma imagem sempre, builds reproduzíveis);
2. `teleop-twist-keyboard` (ferramenta manual);
3. dependências do nosso pacote lidas do `package.xml` pelo `rosdep` (`python3-serial`, `image_transport_plugins`);
4. nosso código (`src/`) compilado com `colcon build` em `/ws/install`;
5. `entrypoint.sh` carrega o ROS e o workspace antes de qualquer comando.

**Execução** (compose):

| Opção | Por quê |
|---|---|
| `network_mode: host` | o DDS usa direto o Wi-Fi do robô (sem NAT do Docker), o notebook descobre os nós |
| `ipc: host` | memória compartilhada do DDS entre processos |
| `privileged: true` + `/dev:/dev` | acesso à serial `/dev/ttyAMA0` |
| `./robot.yaml` montado sobre o da imagem | parâmetros editáveis no robô sem recompilar |
| `ROS_DOMAIN_ID=42` | isola nossa equipe das outras na mesma rede |
| `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET` | descobre nós em outras máquinas da rede |
| `ROS_STATIC_PEERS` | IPs fixos para redes que bloqueiam multicast (hotspot iPhone, `iot`) |
| comando | `ros2 launch wavego_ros robot.launch.py camera_bridge:=true` |

---

## 5. O pacote `wavego_ros`

```
src/wavego_ros/
├── package.xml, setup.py, setup.cfg      pacote ament_python; setup.py define os executáveis
├── launch/robot.launch.py                sobe wavego_driver (+ camera_bridge)
├── config/robot.yaml                     parâmetros dos nós
├── wavego_ros/
│   ├── protocol.py                       JSON do ESP32 (Python puro, testável sem ROS)
│   ├── driver_node.py                    nó wavego_driver
│   ├── camera_bridge_node.py             nó camera_bridge
│   ├── open_loop_node.py                 desafio 2
│   ├── motion_tests.py                   calibração (interativo)
│   └── diag_servos.py                    diagnóstico dos servos (interativo)
└── test/
    ├── test_protocol.py                  testes unitários do protocol.py
    └── fake_esp32.py                     ESP32 falso (porta serial virtual) para testar sem robô
```

**Launch** ([`robot.launch.py`](src/wavego_ros/launch/robot.launch.py)): argumentos `camera_bridge` (padrão `true`)
e `dry_run` (padrão `false`: sem serial, só registra os comandos — para testar num PC).

### 5.1 Nó `wavego_driver` ([`driver_node.py`](src/wavego_ros/wavego_ros/driver_node.py))

| | Tópico | Tipo | |
|---|---|---|---|
| assina | `/cmd_vel` | `geometry_msgs/Twist` | `linear.x` anda, `angular.z` gira (+ = esquerda) |
| assina | `/wavego/json` | `std_msgs/String` | JSON bruto repassado ao ESP32 (validado antes) |
| assina | `/wavego/func` | `std_msgs/Int32` | vira `{"T":112,"func":n}` |
| publica | `/wavego/battery` | `sensor_msgs/BatteryState` | tensão, de cada `{"T":1001}` |
| publica | `/wavego/feedback` | `std_msgs/String` | toda linha JSON recebida do ESP32 |

Funcionamento:
- **`on_cmd_vel`**: converte o Twist em `(FB, LR)` com `twist_to_fb_lr` (limiares 0,05 m/s e 0,1 rad/s; se andar e
  girar vierem juntos, `prefer: turn` escolhe girar) e envia **na hora** se mudou.
- **`tick`** (a cada `resend_period` = 0,2 s): reenvia o movimento atual (o ESP32 não perde o comando) e aplica o
  **watchdog**: sem `/cmd_vel` por `cmd_timeout` = 0,5 s → `FB=0, LR=0`.
- **`read_loop`** (thread): lê a serial, separa as linhas, publica o feedback e a bateria.
- **Ao sair** (Ctrl+C, erro): manda parar.

Parâmetros em [`config/robot.yaml`](src/wavego_ros/config/robot.yaml): `port` (vazio = automático), `baud`,
`cmd_timeout`, `resend_period`, `linear_threshold`, `angular_threshold`, `prefer`.

### 5.2 Nó `camera_bridge` ([`camera_bridge_node.py`](src/wavego_ros/wavego_ros/camera_bridge_node.py))

Conecta em `127.0.0.1:8555`, lê quadros `[timestamp double][tamanho uint32][JPEG]` e publica
`/camera/image_raw/compressed` (`sensor_msgs/CompressedImage`, `format: jpeg`, ~16 fps a 640×480). Se a ponte do host
não estiver rodando, tenta de novo a cada 2 s.

**Por que uma ponte fora do Docker?** As câmeras do Pi 5 passam pelo ISP "PiSP", que só o libcamera da Raspberry Pi
conhece. O libcamera dos pacotes ROS (0.8.0) não tem esse suporte, então o `camera_ros` não vê nenhuma câmera. A
Picamera2 do Raspberry Pi OS (a mesma do app Waveshare) funciona: ela lê e comprime no host, e o container só publica.

### 5.3 Programas sob demanda

Rodam com `docker exec` (ou no notebook), e são apenas clientes dos tópicos:

| Programa | Publica | Assina | Para quê |
|---|---|---|---|
| `open_loop_node.py` | `/cmd_vel` (10 Hz) | — | desafio 2 ([DEFI2.md](DEFI2.md)) |
| `motion_tests.py` | `/cmd_vel` | `/wavego/battery` | calibração: v, ω, desvio |
| `diag_servos.py` | `/wavego/json` (`{"T":106}` a 8 Hz), `/cmd_vel` | `/wavego/feedback` | posição real dos 12 servos |

---

## 6. Grafo de tópicos

```
  open_loop / motion_tests / teleop ──/cmd_vel────────┐
  diag_servos ────────────────────────/wavego/json────┤
  (qualquer) ─────────────────────────/wavego/func────┤
                                                       ▼
                                               ┌──────────────┐   UART   ┌───────┐
                                               │wavego_driver │◄────────►│ ESP32 │
                                               └──────────────┘          └───────┘
  motion_tests ◄──────────────────────/wavego/battery──┤
  diag_servos  ◄──────────────────────/wavego/feedback─┘

  camera_bridge.py (host) ──TCP──► camera_bridge ──/camera/image_raw/compressed──► notebook
                                                    (image_transport republish → /camera/image → rqt_image_view)
```

---

## 7. Rede e descoberta (DDS)

- O ROS 2 usa DDS: cada nó anuncia-se por **multicast UDP** e os outros o descobrem sozinhos.
- Os nós só se veem com o **mesmo `ROS_DOMAIN_ID`** (42) e com `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET` (no notebook:
  `jazz --lab`, que configura isso).
- **Wi-Fi do robô (`Brazilian`)**: multicast funciona, nada a configurar.
- **`iot` da escola**: o nome `br.local` (mDNS, multicast) responde, então o multicast passa; a descoberta do ROS 2
  entre notebook e robô nessa rede ainda não foi testada.
- **Se o notebook não vir os tópicos** (rede que bloqueia multicast, como o hotspot do iPhone): colocar o IP do
  outro lado em `ROS_STATIC_PEERS` **nos dois lados**:
  - no robô, em `~/wavego_ros2/.env`: `ROS_STATIC_PEERS=<IP do notebook>` (veja com `hostname -I`), depois `start_ros.sh`;
  - no notebook: `export ROS_STATIC_PEERS=<IP do robô>` antes dos comandos `ros2`.
- Nada disso é preciso para o desafio 2: o `open_loop` roda **dentro** do robô; o notebook só abre o SSH.
- Robô e notebook precisam estar na **mesma rede** (um hotspot com NAT entre eles não funciona).

---

## 8. Compilar e implantar

```
notebook (x86)                                                     robô (arm64)
./scripts/build_arm64.sh                                           ~/wavego_ros2/
  docker buildx --platform linux/arm64 (emulação QEMU)               docker-compose.yml, .env, robot.yaml
  → wavego-ros_arm64.tar.gz (~600 MB)                                start_ros.sh, camera_bridge.py
./scripts/deploy.sh  ── scp dos arquivos ───────────────────────►     open_loop_node.py, motion_tests.py,
                     ── tar.gz direto no `docker load` ─────────►     diag_servos.py
                        (sem gravar no cartão SD) + prune da imagem antiga
```

| Mudou… | O que fazer |
|---|---|
| `open_loop_node.py`, `motion_tests.py`, `diag_servos.py` | só copiar (`scp` para `~/wavego_ros2/` e `docker cp` para `/tmp/`) |
| `robot.yaml`, `.env` | editar no robô e rodar `start_ros.sh` de novo |
| `driver_node.py`, `protocol.py`, `camera_bridge_node.py`, launch, `package.xml`, `Dockerfile` | `build_arm64.sh` + `deploy.sh` (~15–30 min de compilação) |

Teste sem robô (imagem x86 com ESP32 e câmera falsos):
```bash
docker build -t wavego-ros:jazzy-amd64-test .
docker run --rm -v "$PWD/scripts:/scripts" wavego-ros:jazzy-amd64-test bash /scripts/test_in_container.sh
```

> Estado atual: a imagem no robô ainda contém o `camera_ros` (removido do código em 07/12, sem uso). Some no próximo
> `build_arm64.sh` + `deploy.sh`; até lá não atrapalha.

---

## 9. Mecanismos de segurança

| Mecanismo | Onde |
|---|---|
| watchdog de 0,5 s sem `/cmd_vel` → para | `wavego_driver.tick` |
| comando de parada ao fechar o driver | `wavego_driver.shutdown` |
| `open_loop` / `motion_tests` publicam Twist zero ao terminar ou no Ctrl+C | nos próprios programas |
| JSON inválido em `/wavego/json` é recusado | `wavego_driver.on_json` |
| aviso de bateria < 7,0 V | `motion_tests` |

---

## 10. Como estender (ex.: desafio 3)

Um nó novo de visão (ArUco) entra sem mexer no resto:
1. assina `/camera/image_raw/compressed` (ou `/camera/image` depois do `republish`), detecta os marcadores e calcula
   a posição do robô;
2. publica `/cmd_vel` como o `open_loop`, mas corrigindo a cada passo com a posição medida (malha fechada).

Pode rodar no notebook (mais CPU, mas atraso do Wi-Fi) ou no container (adicionar ao `setup.py` e ao launch, e
recompilar a imagem).
