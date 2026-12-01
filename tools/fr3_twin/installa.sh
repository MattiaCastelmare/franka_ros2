#!/bin/bash
# Installa il gemello digitale FR3 su questo PC (una volta sola; rilanciarlo ricrea il container, i risultati restano).
#   ./installa.sh
# Variabili (opzionali):
#   KUKA_REPO=~/Desktop/kuka-thales-tesi     repo KUKA (montato nel container come /kuka: run del lab, script di confronto)
#   PERCEZIONE=<cartella site-packages con torch>   se non viene trovata da sola (vedi LEGGIMI.md, passo 2)
set -e
B=$(cd "$(dirname "$0")" && pwd)
WS=${FR3_WS:-$(cd "$B/../.." && pwd)}            # 1/12: the franka_ros2 repo is the workspace (/ros2_ws/src)
DK=${FR3_DOCKER:-$HOME/Desktop/fr3_twin/docker}   # image, libraries, torch: not in git (15 GB)
KUKA_REPO=${KUKA_REPO:-$HOME/Desktop/kuka-thales}   # only the lab runs are read from it
IMG=franka_ros2-franka_ros2:latest
NAME=${FR3_CONTAINER:-fr3_twin}

echo "== 1/4 immagine Docker"
if docker image inspect $IMG > /dev/null 2>&1; then echo "   $IMG gia' presente"; else
  [ -f "$DK/immagine_fr3.tar.gz" ] || { echo "manca docker/immagine_fr3.tar.gz"; exit 1; }
  gunzip -c "$DK/immagine_fr3.tar.gz" | docker load
fi

echo "== 2/4 librerie del container (python ~/.local, install ROS)"
E=$DK/estratto; mkdir -p "$E"
[ -d "$E/.local" ] || tar -C "$E" -xzf "$DK/python_locale.tar.gz"
[ -d "$E/install" ] || tar -C "$E" -xzf "$DK/ros2_install.tar.gz"
[ -d "$E/build/franka_experiments" ] || tar -C "$E" -xzf "$DK/ros2_build_fe.tar.gz"   # metadati di franka_experiments (installato in sviluppo)
# torch, TensorRT, mediapipe: dalla percezione del KUKA (stessi file del laptop), montata in /opt/percezione
echo /opt/percezione > "$E/.local/lib/python3.10/site-packages/shared_perception.pth"

echo "== 3/4 percezione (torch)"
if [ -z "$PERCEZIONE" ]; then
  for c in "$DK/percezione" "$KUKA_REPO/.perception_env/site-packages" "$HOME/Desktop/franka_ros2/.hand_tmp/shared_perception"; do
    [ -d "$c/torch" ] && { PERCEZIONE=$c; break; }
  done
fi
[ -n "$PERCEZIONE" ] && [ -d "$PERCEZIONE/torch" ] || { echo "torch non trovato: passa PERCEZIONE=<cartella site-packages con torch> (LEGGIMI.md, passo 2)"; exit 1; }
echo "   $PERCEZIONE"

echo "== 4/4 container $NAME"
docker rm -f $NAME > /dev/null 2>&1 || true
X11=(); [ -d /tmp/.X11-unix ] && X11=(-v /tmp/.X11-unix:/tmp/.X11-unix -e DISPLAY=${DISPLAY:-:0} -e QT_X11_NO_MITSHM=1)
KV=(); [ -d "$KUKA_REPO" ] && KV=(-v "$KUKA_REPO:/kuka")
# --network none: il gemello non vede la rete, quindi non puo' parlare con il robot vero (ROS 2 gira sul loopback del container)
docker create --name $NAME --network none --gpus all --ipc host --shm-size 2g \
  -e NVIDIA_VISIBLE_DEVICES=all -e NVIDIA_DRIVER_CAPABILITIES=all \
  -e FASTRTPS_DEFAULT_PROFILES_FILE=/ros2_ws/src/fastdds_no_shm.xml \
  -v "$WS:/ros2_ws/src" -v "$E/.local:/home/user/.local" -v "$E/install:/ros2_ws/install" -v "$E/build/franka_experiments:/ros2_ws/build/franka_experiments" \
  -v "$PERCEZIONE:/opt/percezione:ro" "${KV[@]}" "${X11[@]}" \
  -it $IMG /bin/bash > /dev/null
docker start $NAME > /dev/null
docker exec $NAME bash -lc 'python3 -c "import mujoco, pinocchio, torch; print(\"   mujoco\", mujoco.__version__, \"| pinocchio\", pinocchio.__version__, \"| torch\", torch.__version__, \"| GPU\", torch.cuda.is_available())"'
echo "Fatto. Prova: ./simula.py prova 1   (LEGGIMI.md, passo 4)"
