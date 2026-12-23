#!/usr/bin/env bash
# Install or remove the persistent Quest USB permission. Needs sudo.
set -euo pipefail
cd "$(dirname "$0")"
rule=/etc/udev/rules.d/70-g1-quest.rules
case "${1:-install}" in
  install) sudo install -m 0644 70-g1-quest.rules "$rule" ;;
  remove) sudo rm -f "$rule" ;;
  *) echo "Usage: $0 [install|remove]" >&2; exit 2 ;;
esac
sudo udevadm control --reload
sudo udevadm trigger --subsystem-match=usb --attr-match=idVendor=2833
echo "Done. Reconnect the Quest cable."
