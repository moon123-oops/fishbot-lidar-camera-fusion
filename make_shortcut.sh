#!/usr/bin/env bash
set -e
cd "$(dirname "$(readlink -f "$0")")"
cat > FishBot.desktop <<EOF
[Desktop Entry]
Type=Application
Name=FishBot 控制台
Exec="$PWD/start_fishbot.sh"
Path=$PWD
Icon=applications-engineering
Terminal=false
Categories=Development;
EOF
chmod +x FishBot.desktop
