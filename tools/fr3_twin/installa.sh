#!/bin/bash
# Crea il container unico `franka_ros2` della tesi (1/12/2026): robot vero, gemello FR3 e sviluppo nello stesso container,
# dall'immagine franka_ros2:tesi (docker/Dockerfile.tesi). Rilanciarlo ricrea il container; i risultati (nella repo) restano.
#   ./installa.sh
# Variabili (opzionali):
#   PERCEZIONE=<site-packages con torch>     se non viene trovata da sola
#   FR3_DOCKER=~/Desktop/fr3_twin/docker     dove stanno gli archivi se l'immagine va caricata o costruita
#   FR3_CONTAINER=franka_ros2                nome del container
set -e
B=$(cd "$(dirname "$0")" && pwd)
WS=${FR3_WS:-$(cd "$B/../.." && pwd)}            # la repo franka_ros2 e' la ws del container (/ros2_ws/src)
DK=${FR3_DOCKER:-$HOME/Desktop/fr3_twin/docker}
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

echo "== 2/3 percezione (torch, TensorRT, mediapipe)"
if [ -z "$PERCEZIONE" ]; then
  for c in "$WS/.fr3_assets/perception" "$DK/percezione" "$WS/.hand_tmp/shared_perception"; do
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
# Il gemello usa ROS_LOCALHOST_ONLY e un dominio dedicato (simula.py).
docker create --name $NAME --network host --privileged --gpus all --ipc host --memory 20g \
  --cap-add SYS_NICE --ulimit rtprio=99 --ulimit rttime=-1 --ulimit memlock=-1 \
  -e NVIDIA_VISIBLE_DEVICES=all -e NVIDIA_DRIVER_CAPABILITIES=all \
  -e FASTRTPS_DEFAULT_PROFILES_FILE=/ros2_ws/src/fastdds_no_shm.xml \
  -e HANDOVER_MODELS_ROOT=/ros2_ws/src/.fr3_assets/models \
  -v "$WS:/ros2_ws/src" -v "$WS/limits.conf:/etc/security/limits.conf" -v /dev:/dev \
  -v "$PERCEZIONE:/opt/percezione:ro" "${X11[@]}" \
  -it $IMG /bin/bash > /dev/null
docker start $NAME > /dev/null
# The image contains an older copy-install. Use fresh directories for the symlink build.
docker exec "$NAME" bash -lc '
  set -e
  cd /ros2_ws
  source /opt/ros/humble/setup.bash
  backup=$(mktemp -d /tmp/fr3-image.XXXXXX)
  for dir in build install; do
    for pkg in franka_experiments franka_msgs franka_gripper; do
      if [ -d "$dir/$pkg" ]; then mv "$dir/$pkg" "$backup/${dir}_$pkg"; fi
    done
  done
  export CMAKE_PREFIX_PATH="/ros2_ws/install/libfranka:${CMAKE_PREFIX_PATH:-}"
  colcon build --symlink-install --packages-select franka_msgs franka_gripper franka_thales_msgs franka_experiments franka_thales_experiments'
docker exec $NAME bash -lc 'python3 -c "import mujoco, pinocchio, torch; print(\"   mujoco\", mujoco.__version__, \"| pinocchio\", pinocchio.__version__, \"| torch\", torch.__version__, \"| GPU\", torch.cuda.is_available())"'
echo "Fatto. Entra con: docker exec -it $NAME bash    Prova del gemello: ./simula.py prova 1"
