#!/usr/bin/env bash
# Copia el código del PC al robot y comprueba que ha llegado igual.
#
#   bash scripts/desplegar.sh          # pregunta antes de sobrescribir lo que sea distinto
#   bash scripts/desplegar.sh -y       # sin preguntar
#
# - Copia los .py de src/, scripts/ y tests/ (no los .json de calibración: se generan en el robot).
# - Escribe ~/WaCLI/VERSION en el robot (commit + fecha): tesoro.py lo muestra al arrancar, para
#   saber siempre qué versión se está probando.
# - Si el robot no responde o algún archivo no llega idéntico, termina con ERROR (código 1).
#
# Variables: WACLI_HOST (por defecto raspberrypi.local), WACLI_DIR (por defecto WaCLI).
set -euo pipefail
HOST=${WACLI_HOST:-raspberrypi.local}
DIR=${WACLI_DIR:-WaCLI}
SI=${1:-}
cd "$(dirname "$0")/.."

mapfile -t FILES < <( { git ls-files 'src/*.py' 'scripts/*.py' 'tests/*.py';
                        git ls-files --others --exclude-standard 'src/*.py' 'scripts/*.py' 'tests/*.py'; } | sort -u )
VER="$(git describe --tags --always --dirty) $(date '+%Y-%m-%d %H:%M')"
echo "Versión a desplegar: $VER (${#FILES[@]} archivos) -> $HOST:~/$DIR"

LOCAL=$(md5sum "${FILES[@]}" | sed 's/ \*/  /')
# Archivos cuya huella local no coincide con la remota (o que no existen en el robot)
distintos() { awk 'NR==FNR {r[$2]=$1; next} r[$2] != $1 {print $2}' <(echo "$1") <(echo "$LOCAL"); }

# 1) Qué hay en el robot (también comprueba que responde)
if ! REMOTO=$(ssh -o ConnectTimeout=8 "$HOST" "cd ~/$DIR && md5sum ${FILES[*]} 2>/dev/null; true"); then
    echo "ERROR: el robot ($HOST) no responde. NO se ha desplegado nada." >&2
    exit 1
fi
CAMBIAN=$(distintos "$REMOTO")
if [ -z "$CAMBIAN" ]; then
    echo "El robot ya tiene estos archivos idénticos."
else
    echo "Archivos que cambian en el robot:"
    echo "$CAMBIAN" | sed 's/^/  /'
    if [ "$SI" != "-y" ]; then
        read -r -p "¿Sobrescribirlos? (si alguno se editó directamente en el robot, se perderá) [s/N] " r
        [[ "$r" =~ ^[sS] ]] || { echo "Cancelado."; exit 1; }
    fi
fi

# 2) Copia (una sola conexión) + VERSION
echo "$VER" > VERSION
tar cf - VERSION $CAMBIAN | ssh "$HOST" "cd ~/$DIR && tar xf -"
rm -f VERSION

# 3) Comprobación
REMOTO=$(ssh "$HOST" "cd ~/$DIR && md5sum ${FILES[*]} 2>/dev/null; echo \"VERSION \$(cat VERSION)\"")
MAL=$(distintos "$(echo "$REMOTO" | grep -v '^VERSION ')")
if [ -n "$MAL" ]; then
    echo "ERROR: estos archivos no coinciden en el robot tras copiar:" >&2
    echo "$MAL" | sed 's/^/  /' >&2
    exit 1
fi
echo "OK: desplegado y comprobado. En el robot: $(echo "$REMOTO" | grep '^VERSION ' | cut -d' ' -f2-)"
