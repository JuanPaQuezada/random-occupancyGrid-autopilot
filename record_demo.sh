#!/bin/bash
mkdir -p docs/media
./run_sim.sh &
SIM_PID=$!

echo "Esperando 5 segundos a que cargue RViz..."
sleep 5

echo "Grabando 12 segundos de simulación..."
docker exec maze_autopilot_sim bash -c "apt-get update -qq && apt-get install -y -qq ffmpeg && ffmpeg -y -f x11grab -video_size 1280x720 -framerate 15 -i \$DISPLAY -t 12 -c:v libx264 -pix_fmt yuv420p /workspace/docs/media/demo_autopilot.mp4"

echo "Deteniendo simulación y generando GIF..."
docker stop maze_autopilot_sim > /dev/null 2>&1 || true
kill $SIM_PID > /dev/null 2>&1 || true

ffmpeg -y -i docs/media/demo_autopilot.mp4 -vf "setpts=0.65*PTS,fps=12,scale=800:-1:flags=lanczos" docs/media/demo_autopilot.gif
echo "¡Listo! Archivos guardados en docs/media/demo_autopilot.mp4 y .gif"
