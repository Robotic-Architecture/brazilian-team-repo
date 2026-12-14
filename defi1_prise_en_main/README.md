# Défi 1 – Prise en main (WAVEGO Pro)

⭐ Objectif : faire marcher le robot le long d'une boucle prédéfinie (rectangle), **en contrôle manuel**.

## Architecture du robot

| | ESP32 (lower computer) | Raspberry Pi (upper computer) |
|---|---|---|
| Rôle | marche (cinématique inverse, allure), servos, IMU | vision, stratégie, nos programmes |
| Wi-Fi par défaut | AP `WAVEGO` / `12345678` | AP `AccessPopup` / `1234567890` |
| Adresse | `192.168.4.1` (page web de contrôle) | `192.168.50.5` : `:5000` app web, `:8888` JupyterLab, SSH |
| Lien entre les deux | UART, JSON, 115200 bauds (ex. `{"T":111,"FB":1,"LR":0}`) | |

⚠️ Tous les robots de la salle ont **les mêmes noms de réseau, mots de passe et IP** : il faut les changer d'abord, sinon on peut piloter le robot d'une autre équipe.

## 1. Démarrage

- Batterie : 2 × 18650 en série (≈ 8,4 V chargée, 1–2 h d'autonomie). Charger avant la séance.
- Poser le robot au sol (ou sur un support pattes dans le vide), allumer l'interrupteur, attendre le bip et l'écran OLED.
- L'écran OLED affiche les IP : ligne `E` (Ethernet), ligne `W` (Wi-Fi : AP ou IP en mode STA), ports `5000`/`8888`.

## 2. Renommer le réseau de l'ESP32

1. Se connecter au Wi-Fi `WAVEGO` (mot de passe `12345678`), ouvrir **Chrome** sur `http://192.168.4.1`.
2. Dans la zone de commande JSON, envoyer (remplacer EQUIPE_X, le mot de passe et le canal) :
   ```json
   {"T":400,"mode":1,"ap_ssid":"WAVEGO_EQUIPE_X","ap_password":"motdepasse8+","channel":6,"sta_ssid":"","sta_password":""}
   ```
   - Canaux Wi-Fi qui ne se chevauchent pas : 1, 6, 11 → un canal différent par équipe.
   - Le réglage est enregistré dans la mission `boot` de l'ESP32 : il reste après redémarrage.
3. Se reconnecter au nouveau réseau, vérifier avec `{"T":401}`.

## 3. Renommer le réseau de la Raspberry Pi

1. Se connecter au Wi-Fi `AccessPopup` (`1234567890`), puis `ssh <user>@192.168.50.5`
   (identifiants : demander à l'équipe ; au départ, ceux de la documentation Waveshare).
2. Lancer l'utilitaire AccessPopup (dossier `ugv_rpi/AccessPopup` du dépôt sur le robot) :
   ```bash
   find ~ -name installconfig.sh -path "*AccessPopup*"
   cd <dossier trouvé> && sudo ./installconfig.sh
   ```
   - option **2** : nouveau SSID/mot de passe du point d'accès (ex. `PI_EQUIPE_X`) ;
   - option **6** : nouveau hostname (ex. `wavego-equipe-x`) ;
   - option **5** (optionnel) : faire rejoindre au robot un hotspot de téléphone (mode STA).
3. Pour se connecter par nom (guide du prof `sshConnectionToBlueROv.md`) :
   ```bash
   sudo apt install avahi-daemon && sudo systemctl enable --now avahi-daemon
   # puis depuis le PC : ssh <user>@wavego-equipe-x.local
   ```

## 4. ⭐ Boucle en contrôle manuel

- Le plus simple : page web de l'ESP32 (`192.168.4.1`), flèches directionnelles ; boutons utiles : *STEADY START/STOP* (équilibre), *Staylow*.
- Alternative : app web de la Pi (`http://<IP Pi>:5000`), utilisable depuis un téléphone.
- S'entraîner sur le rectangle (lignes droites + virages à 90°), **filmer** la démonstration.

## 5. Environnement de travail (préparer le défi 2)

- **Recommandé pour commencer : JupyterLab** (`http://<IP Pi>:8888`), déjà installé, avec les tutoriels Waveshare (02 contrôle du châssis, 07–08 commandes JSON).
  Le défi 2 se fait en envoyant des séquences `{"T":111,"FB":…,"LR":…}` sur le port série vers l'ESP32
  (`FB` et `LR` sont des entiers −1, 0 ou 1 : pas de vitesse intermédiaire).
- ROS 2 : mis en place sur le robot avec Docker (l'OS du robot n'est pas Ubuntu), voir [`../wavego_ros2/`](../wavego_ros2/).

## Vérifié sur place

- Raspberry Pi 5, OS 64 bits (aarch64) ; l'ESP32 est sur `/dev/ttyAMA0` (sur Pi 5, `/dev/serial0` est l'UART de debug).
- `LR` dans `{"T":111}` fait tourner sur place (`LR=−1` à gauche) ; `FB=1` avec `LR=±1` marche en diagonale sans tourner.
- Le robot de l'équipe répond au nom `br.local` (Wi-Fi `iot` de l'école ou son propre Wi-Fi `Brazilian`).
