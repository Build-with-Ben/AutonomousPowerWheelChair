#!/usr/bin/env bash
# Render boot/*.template into rendered/ using values from secrets.env.
# rendered/ and secrets.env are gitignored - the real PSK and key never get
# committed to what may be a public repo.
set -euo pipefail
cd "$(dirname "$0")"

[ -f secrets.env ] || { echo "ERROR: secrets.env missing. Copy secrets.env.example and fill it in." >&2; exit 1; }
# shellcheck disable=SC1091
source ./secrets.env

: "${WIFI_SSID:?set in secrets.env}"
: "${WIFI_PSK:?set in secrets.env}"
: "${PASSWD_HASH:?set in secrets.env}"
: "${SSH_PUBKEY_FILE:=$HOME/.ssh/id_ed25519.pub}"

[ -f "$SSH_PUBKEY_FILE" ] || { echo "ERROR: no pubkey at $SSH_PUBKEY_FILE" >&2; exit 1; }
SSH_PUBKEY="$(tr -d '\n' < "$SSH_PUBKEY_FILE")"

case "$PASSWD_HASH" in
  '<'*|'') echo "ERROR: PASSWD_HASH still a placeholder. Run: openssl passwd -6" >&2; exit 1;;
  \$6\$*) ;;
  *) echo "WARNING: PASSWD_HASH does not look like a SHA-512 crypt hash (\$6\$...)" >&2;;
esac

mkdir -p rendered
# python3 for substitution: no sed escaping traps with / or & in a PSK.
WIFI_SSID="$WIFI_SSID" WIFI_PSK="$WIFI_PSK" PASSWD_HASH="$PASSWD_HASH" SSH_PUBKEY="$SSH_PUBKEY" \
python3 - <<'PY'
import os, pathlib
subs = {
    "__WIFI_SSID__":   os.environ["WIFI_SSID"],
    "__WIFI_PSK__":    os.environ["WIFI_PSK"],
    "__PASSWD_HASH__": os.environ["PASSWD_HASH"],
    "__SSH_PUBKEY__":  os.environ["SSH_PUBKEY"],
}
for tpl in pathlib.Path("boot").glob("*.template"):
    text = tpl.read_text()
    for k, v in subs.items():
        text = text.replace(k, v)
    left = [k for k in subs if k in text]
    if left:
        raise SystemExit(f"{tpl}: unreplaced placeholders {left}")
    out = pathlib.Path("rendered") / tpl.name.removesuffix(".template")
    out.write_text(text)
    print(f"  {tpl} -> {out}")
PY
cp -f boot/config.txt.additions rendered/
chmod 600 rendered/user-data rendered/network-config
echo
echo "Rendered into $(pwd)/rendered/ :"
ls -1 rendered/
cat <<'MSG'

Next: flash the card, then copy onto its "system-boot" partition:
    cp rendered/user-data rendered/network-config /media/$USER/system-boot/
    printf 'instance-id: wheelchair-pi-01\n' > /media/$USER/system-boot/meta-data
MSG
