#!/bin/bash
# ==============================================================================
# MTC UGV — Docker İmajı Derleme ve Ön Kontrol Betiği
# Kullanım: ./kurulum.sh
# ==============================================================================
ROOT_DIR="/home/enes/Desktop/UGV"
if [ ! -d "$ROOT_DIR" ]; then
    ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
fi
cd "$ROOT_DIR/sim" || exit 1

HATA=0
hata() { echo "[EKSIK] $*"; HATA=1; }
tamam() { echo "[TAMAM] $*"; }

# 1) Docker
if command -v docker >/dev/null 2>&1; then tamam "docker: $(docker --version)"
else hata "docker yok. Kurulum: https://docs.docker.com/engine/install/ubuntu/"; fi

# 2) docker compose v2
if docker compose version >/dev/null 2>&1; then tamam "docker compose: $(docker compose version --short)"
else hata "'docker compose' (v2) yok. 'sudo apt install docker-compose-plugin' (Docker deposundan)."; fi

# 3) Kullanici docker grubunda mi / daemon erisimi
if docker info >/dev/null 2>&1; then tamam "docker daemon erisimi var"
else hata "docker daemon'a erisilemiyor. 'sudo usermod -aG docker \$USER' sonra oturumu kapatin (ya da 'newgrp docker')."; fi

# 4) NVIDIA surucu
if command -v nvidia-smi >/dev/null 2>&1 && nvidia-smi >/dev/null 2>&1; then
  tamam "NVIDIA surucu: $(nvidia-smi --query-gpu=name,driver_version --format=csv,noheader | head -1)"
else hata "nvidia-smi calismiyor. NVIDIA surucusunu kurun ('sudo ubuntu-drivers autoinstall' ve yeniden baslatin). GPU yoksa docker-compose.nogpu.yml kullanin."; fi

# 5) NVIDIA Container Toolkit
if command -v nvidia-ctk >/dev/null 2>&1; then
  tamam "NVIDIA Container Toolkit: $(nvidia-ctk --version 2>&1 | head -1)"
  if docker info 2>/dev/null | grep -qiE 'nvidia|cdi'; then tamam "docker nvidia runtime/CDI gorunuyor"
  else hata "docker nvidia runtime/CDI yok. 'sudo nvidia-ctk runtime configure --runtime=docker && sudo systemctl restart docker'"; fi
else hata "nvidia-ctk yok. NVIDIA Container Toolkit kurun."; fi

# 6) Bos disk >= 15 GB
DIZIN=/var/lib/docker; [ -d "$DIZIN" ] || DIZIN=/
BOS_GB=$(df -BG --output=avail "$DIZIN" 2>/dev/null | tail -1 | tr -dc '0-9')
if [ -n "$BOS_GB" ] && [ "$BOS_GB" -ge 15 ]; then tamam "bos disk: ${BOS_GB} GB ($DIZIN)"; [ "$BOS_GB" -lt 20 ] && echo "  Uyari: 20 GB alti, derleme sinirda kalabilir."
else hata "bos disk yetersiz: ${BOS_GB:-?} GB (en az 15 GB gerekir, 20 GB onerilir, $DIZIN)."; fi

# 7) DISPLAY
if [ -n "$DISPLAY" ]; then tamam "DISPLAY=$DISPLAY"
else hata "DISPLAY bos. Grafik oturumunda bir terminalden calistirin."; fi

if [ "$HATA" -ne 0 ]; then
  echo; echo "Yukaridaki eksikleri giderip tekrar calistirin."; exit 1
fi

echo; echo "On kontroller tamam. Imaj derleniyor (ilk derleme ~20-30 dk) ..."
docker compose build || { echo "Derleme BASARISIZ."; exit 1; }
echo "Bitti. Siradaki adim: ./sitl.sh"
