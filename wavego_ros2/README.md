# wavego_ros2 – ROS 2 (Jazzy) em Docker no WAVEGO Pro

O robô vira um conjunto de tópicos ROS 2 (`/cmd_vel`, `/wavego/battery`, `/camera/...`): um driver no robô traduz
esses tópicos em comandos JSON para o ESP32, e todo o resto (desafios, testes, notebook) só publica e lê tópicos.

| Documento | Para quê |
|---|---|
| [DEFI2.md](DEFI2.md) | desafio 2 completo: percurso, abordagem, código, procedimento no dia |
| [ARQUITETURA_ROS2.md](ARQUITETURA_ROS2.md) | como o sistema é montado: hardware, container, nós, tópicos, rede, compilação |
| [TESTES_MOVIMENTO.md](TESTES_MOVIMENTO.md) | guia para medir o robô (velocidades, desvio) e diagnosticar os servos |

## Arquivos

| Caminho | Conteúdo |
|---|---|
| `src/wavego_ros/` | pacote ROS 2: `driver_node`, `camera_bridge_node`, `open_loop_node` (desafio 2), `motion_tests` (calibração), `diag_servos` (servos), `protocol`; `config/robot.yaml`; `launch/robot.launch.py`; `test/` |
| `host/camera_bridge.py` | ponte da câmera, roda no Raspberry Pi OS (fora do Docker) |
| `Dockerfile`, `entrypoint.sh`, `docker-compose.yml`, `.env` | imagem e execução do container no robô |
| `scripts/` | `build_arm64.sh` (compila a imagem), `deploy.sh` (envia ao robô), `start_ros.sh` (liga tudo no robô), `robot_setup.sh` (instalação única), `test_in_container.sh` (teste sem robô) |
| `resultados/` | medições feitas no robô em 30/11 (testes de movimento, diagnóstico dos servos) |

No robô, tudo fica em `~/wavego_ros2/`.

## Conectar ao robô

O nome **`ws@br.local`** funciona nas duas redes; o IP é a alternativa se o nome falhar.

| Rede do notebook | IP do robô | Observação |
|---|---|---|
| `iot` (escola) | `172.19.147.202` | dado pela rede, pode mudar: confira na tela do robô (linha `W`) |
| Wi-Fi do robô `Brazilian` (sem internet) | `192.168.50.5` | o robô cria esse Wi-Fi quando não encontra a `iot` |

Senhas: pergunte à equipe (não ficam no repositório).

## Início rápido

```bash
ssh ws@br.local                      # ou pelo IP (tabela acima)
~/wavego_ros2/start_ros.sh           # para o app Waveshare, sobe a câmera e o container (o robô não se mexe)
cd ~/wavego_ros2 && for f in motion_tests.py diag_servos.py open_loop_node.py; do docker cp $f wavego:/tmp/; done
docker exec -it wavego bash -c "source /ws/install/setup.bash && cd /tmp && python3 open_loop_node.py"   # desafio 2
~/wavego_ros2/start_ros.sh stop      # desliga
```

Teleop e câmera pelo notebook (mesma rede, ROS 2 Jazzy):
```bash
jazz --lab && export ROS_DOMAIN_ID=42
ros2 run teleop_twist_keyboard teleop_twist_keyboard             # pilotar (i, j, l, k, ,)
ros2 topic echo /wavego/battery --field voltage
ros2 run image_transport republish --ros-args -p in_transport:=compressed -p out_transport:=raw \
    --remap in/compressed:=/camera/image_raw/compressed --remap out:=/camera/image   # câmera (descomprime)
ros2 run rqt_image_view rqt_image_view /camera/image                                # outro terminal
```

## Mudar o código

| Mudou… | Fazer |
|---|---|
| `open_loop_node.py`, `motion_tests.py`, `diag_servos.py` | `scp <arquivo> ws@br.local:~/wavego_ros2/` e, no robô, `docker cp` (como acima) |
| `robot.yaml`, `.env` | editar em `~/wavego_ros2/` no robô e rodar `start_ros.sh` de novo |
| driver, ponte, launch, `package.xml`, `Dockerfile` | `./scripts/build_arm64.sh` (15–30 min) e `./scripts/deploy.sh` |

Teste sem o robô (imagem x86, ESP32 e câmera falsos; nome diferente para não sobrescrever a imagem do robô):
```bash
docker build -t wavego-ros:jazzy-amd64-test .
docker run --rm -v "$PWD/scripts:/scripts" wavego-ros:jazzy-amd64-test bash /scripts/test_in_container.sh
```

## Problemas comuns

| Sintoma | Causa provável |
|---|---|
| `ssh: connect ... timed out` | notebook em outra rede; robô ainda ligando (espere a tela); IP mudou (veja a tela) |
| `could not open port /dev/ttyAMA0` | app da Waveshare ainda rodando: use o `start_ros.sh` (ele o encerra) |
| `No such container: wavego` | o ROS 2 não está ligado: `~/wavego_ros2/start_ros.sh` |
| o notebook não vê os tópicos | `ROS_DOMAIN_ID` diferente, `jazz` sem `--lab`, firewall (`sudo ufw status`); na `iot`, se persistir: `ROS_STATIC_PEERS` (ver [ARQUITETURA_ROS2.md §7](ARQUITETURA_ROS2.md#7-rede-e-descoberta-dds)) |
| conexão cai, robô reinicia no meio de uma manobra | bateria fraca (< 7 V): carregar |
| sem `/camera/...` | `cat ~/wavego_ros2/camera_bridge.log` no robô; `rpicam-hello --list-cameras` |
| `rqt_image_view` fecha sozinho | não abrir o tópico `/compressed` direto: use o `republish` acima |
| robô não anda com o teleop | velocidade do teleop baixa demais: o driver ignora abaixo de 0,05 m/s e 0,1 rad/s |
