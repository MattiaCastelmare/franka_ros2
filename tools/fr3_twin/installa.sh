#!/bin/bash
# Crea il container unico `franka_ros2` della tesi (1/12/2026): robot vero, gemello FR3 e sviluppo nello stesso container,
# dall'immagine franka_ros2:tesi (docker/Dockerfile.tesi). Rilanciarlo ricrea il container; i risultati (nella repo) restano.
#   ./installa.sh
# Variabili (opzionali):
#   KUKA_REPO=~/Desktop/kuka-thales          repo KUKA, montata come /kuka (le run del lab da rigiocare)
#   PERCEZIONE=<site-packages con torch>     se non viene trovata da sola
#   FR3_DOCKER=~/Desktop/fr3_twin/docker     dove stanno gli archivi se l'immagine va caricata o costruita
#   FR3_CONTAINER=franka_ros2                nome del container
set -e
B=$(cd "$(dirname "$0")" && pwd)
WS=${FR3_WS:-$(cd "$B/../.." && pwd)}            # la repo franka_ros2 e' la ws del container (/ros2_ws/src)
DK=${FR3_DOCKER:-$HOME/Desktop/fr3_twin/docker}
KUKA_REPO=${KUKA_REPO:-$HOME/Desktop/kuka-thales}
[ -d "$KUKA_REPO" ] || { [ -d "$HOME/Desktop/kuka-thales-tesi" ] && KUKA_REPO=$HOME/Desktop/kuka-thales-tesi; }
IMG=franka_ros2:tesi
NAME=${FR3_CONTAINER:-franka_ros2}

echo "== 1/3 immagine $IMG"
if docker image inspect $IMG > /dev/null 2>&1; then echo "   gia' presente"
elif [ -f "$DK/immagine_franka_ros2_tesi.tar.gz" ]; then gunzip -c "$DK/immagine_franka_ros2_tesi.tar.gz" | docker load
else
  # da zero: l'immagine di base franka_ros2 + le librerie estratte (cartella estratto/ con .local, install, build/franka_experiments)
  docker image inspect franka_ros2-franka_ros2:latest > /dev/null 2>&1 || gunzip -c "$DK/immagine_fr3.tar.gz" | docker load
  E=$DK/estratto; mkdir -p "$E"
  [ -d "$E/.local" ] || tar -C "$E" -xzf "$DK/python_locale.tar.gz"
  [ -d "$E/install" ] || tar -C "$E" -xzf "$DK/ros2_install.tar.gz"
  [ -d "$E/build/franka_experiments" ] || tar -C "$E" -xzf "$DK/ros2_build_fe.tar.gz"
  docker build -f "$WS/docker/Dockerfile.tesi" -t $IMG "$E"
fi

echo "== 2/3 percezione (torch, TensorRT, mediapipe: gli stessi file del KUKA)"
if [ -z "$PERCEZIONE" ]; then
  for c in "$DK/percezione" "$KUKA_REPO/.perception_env/site-packages" "$WS/.hand_tmp/shared_perception"; do
    [ -d "$c/torch" ] && { PERCEZIONE=$c; break; }
  done
fi
[ -n "$PERCEZIONE" ] && [ -d "$PERCEZIONE/torch" ] || { echo "torch non trovato: passa PERCEZIONE=<site-packages con torch>"; exit 1; }
echo "   $PERCEZIONE"

echo "== 3/3 container $NAME"
if docker container inspect $NAME > /dev/null 2>&1; then
  if [ "$(docker container inspect -f '{{.Config.Image}}' $NAME)" = "$IMG" ]; then docker rm -f $NAME > /dev/null
  else
    # un container con lo stesso nome ma da un'altra immagine (il vecchio franka_ros2): rinominato, MAI cancellato da qui
    OLD=${NAME}_vecchio; docker container inspect $OLD > /dev/null 2>&1 && OLD=${NAME}_vecchio_$(date +%Y%m%d_%H%M%S)
    docker stop $NAME > /dev/null 2>&1 || true; docker rename $NAME $OLD; echo "   il container di prima ora si chiama $OLD"
  fi
fi
X11=(); [ -d /tmp/.X11-unix ] && X11=(-v /tmp/.X11-unix:/tmp/.X11-unix -e DISPLAY=${DISPLAY:-:0} -e QT_X11_NO_MITSHM=1)
KV=(); [ -d "$KUKA_REPO" ] && KV=(-v "$KUKA_REPO:/kuka")
VV=(); [ -d "$KUKA_REPO/.voice_env" ] && VV=(-v "$KUKA_REPO/.voice_env:/opt/voce:ro")   # voce (Whisper, Kokoro, Silero): gli stessi file del KUKA
# HANDOVER_MODELS_ROOT: la rete YOLO mano-oggetto e' quella del KUKA (models/ della repo KUKA, montata in /kuka).
# come docker-compose.yml (robot vero: rete host, tempo reale, /dev, GPU). Il gemello resta isolato dal robot vero e dal KUKA
# perche' gira con ROS_DOMAIN_ID 87 e ROS_LOCALHOST_ONLY=1 (simula.py); il FR3 vero parla via FCI (libfranka), non via DDS.
docker create --name $NAME --network host --privileged --gpus all --ipc host --memory 20g \
  --cap-add SYS_NICE --ulimit rtprio=99 --ulimit rttime=-1 --ulimit memlock=-1 \
  -e NVIDIA_VISIBLE_DEVICES=all -e NVIDIA_DRIVER_CAPABILITIES=all \
  -e FASTRTPS_DEFAULT_PROFILES_FILE=/ros2_ws/src/fastdds_no_shm.xml \
  -e HANDOVER_MODELS_ROOT=/kuka/models \
  -v "$WS:/ros2_ws/src" -v "$WS/limits.conf:/etc/security/limits.conf" -v /dev:/dev \
  -v "$PERCEZIONE:/opt/percezione:ro" "${KV[@]}" "${VV[@]}" "${X11[@]}" \
  -it $IMG /bin/bash > /dev/null
docker start $NAME > /dev/null
# i pacchetti della tesi con la struttura del KUKA (franka_thales_msgs, franka_thales_experiments): compilati nel container
docker exec $NAME bash -lc 'cd /ros2_ws && source /opt/ros/humble/setup.bash && source install/setup.bash && for p in franka_thales_msgs franka_thales_experiments; do [ -d src/$p ] && colcon build --symlink-install --packages-select $p > /tmp/build_$p.log 2>&1 && echo "   $p compilato" || echo "   $p: errore, vedi /tmp/build_$p.log nel container"; done'
docker exec $NAME bash -lc 'python3 -c "import mujoco, pinocchio, torch; print(\"   mujoco\", mujoco.__version__, \"| pinocchio\", pinocchio.__version__, \"| torch\", torch.__version__, \"| GPU\", torch.cuda.is_available())"'
echo "Fatto. Entra con: docker exec -it $NAME bash    Prova del gemello: ./simula.py prova 1"
