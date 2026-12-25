#!/bin/zsh
# Double-click to open the simulator. Close this window to stop it.
cd "$(dirname "$0")" || exit 1
[ -d node_modules ] || npm install || exit 1
npm run build || exit 1
(sleep 2; open "http://localhost:5191/") &
exec npx vite preview --port 5191 --strictPort
