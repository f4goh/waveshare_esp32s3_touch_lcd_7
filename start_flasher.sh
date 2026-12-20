#!/usr/bin/env bash
set -e
cd "$(dirname "$0")"
echo "Serveur Web Flasher démarré sur http://localhost:8080"
echo "Appuyez sur Ctrl+C pour arrêter."
(sleep 1 && xdg-open "http://localhost:8080" >/dev/null 2>&1 || true) &
python3 -m http.server 8080
