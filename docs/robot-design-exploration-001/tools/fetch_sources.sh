#!/bin/sh
# Télécharge les sources externes citées par le dossier et vérifie leurs empreintes SHA-256.
# Usage : sh docs/robot-design-exploration-001/tools/fetch_sources.sh [dossier_cible]   (défaut : ./sources-externes, à ne pas commiter)
# Une empreinte différente signifie que l'éditeur a modifié le document : relire la nouvelle version avant de citer.
set -u
here=$(cd "$(dirname "$0")/.." && pwd)
dest=${1:-sources-externes}
mkdir -p "$dest"
out=$(grep -v '^#' "$here/donnees/sources_externes.sha256" | while read -r sum name url; do
  [ -n "$sum" ] || continue
  if ! curl -fsSL --max-time 120 -o "$dest/$name" "$url"; then echo "INACCESSIBLE  $name  $url"; continue; fi
  got=$(shasum -a 256 "$dest/$name" | cut -d' ' -f1)
  if [ "$got" = "$sum" ]; then echo "OK           $name"; else echo "MODIFIÉ      $name (attendu $sum, obtenu $got)"; fi
done)
echo "$out"
case "$out" in *INACCESSIBLE*|*MODIFIÉ*) exit 1;; esac
