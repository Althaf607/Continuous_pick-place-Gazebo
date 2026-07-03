#!/bin/bash
set -e

echo "=== Unity Hub Installer ==="

# 1. Ensure keyrings directory exists
echo "[1/4] Creating keyrings directory..."
sudo install -d /etc/apt/keyrings

# 2. Add public signing key
echo "[2/4] Downloading and adding Unity GPG key..."
curl -fsSL https://hub.unity3d.com/linux/keys/public | sudo gpg --dearmor -o /etc/apt/keyrings/unityhub.gpg

# 3. Add Unity Hub repository
echo "[3/4] Adding Unity Hub repository to sources..."
echo "deb [arch=amd64 signed-by=/etc/apt/keyrings/unityhub.gpg] https://hub.unity3d.com/linux/repos/deb stable main" | sudo tee /etc/apt/sources.list.d/unityhub.list

# 4. Update and install
echo "[4/4] Updating package index and installing Unity Hub..."
sudo apt-get update
sudo apt-get install -y unityhub

echo "=== Unity Hub installed successfully! ==="
echo "You can now start it by running: unityhub &"
