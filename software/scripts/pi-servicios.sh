#!/usr/bin/env bash
# Apaga en la Pi los servicios de Ubuntu que no usa el robot (ver docs/arquitectura_v2.md, "Servicios").
#   bash software/scripts/pi-servicios.sh            -> deshabilitar
#   bash software/scripts/pi-servicios.sh revertir   -> volver a habilitarlos
# Pide la clave de sudo de la Pi una vez. No toca wallens, ssh ni el WiFi.
set -euo pipefail
PI=${WALLENS_IP:-11.11.41.16}

# Actualizaciones automáticas: pueden quitar CPU, disco y red en pleno parcial.
ACTUALIZACIONES="unattended-upgrades.service apt-daily.timer apt-daily-upgrade.timer fwupd-refresh.timer
 update-notifier-download.timer update-notifier-motd.timer motd-news.timer man-db.timer"
# Sin uso en el robot (solo snapd instalado como snap; sin VM, iSCSI, LVM ni discos externos).
SIN_USO="snapd.service snapd.socket snapd.apparmor.service snapd.autoimport.service snapd.core-fixup.service
 snapd.recovery-chooser-trigger.service snapd.seeded.service open-vm-tools.service vgauth.service
 multipathd.service multipathd.socket open-iscsi.service iscsid.socket lvm2-monitor.service udisks2.service
 apport.service pollinate.service ubuntu-advantage.service lttng-sessiond.service"

if [ "${1:-}" = revertir ]; then
  REMOTO="sudo systemctl unmask ModemManager.service && sudo systemctl enable --now ModemManager.service
          sudo systemctl enable --now $(echo $ACTUALIZACIONES $SIN_USO)"
else
  # ModemManager sondea los seriales USB (CP210x y CH340 del robot): se enmascara.
  REMOTO="sudo systemctl disable --now $(echo $ACTUALIZACIONES $SIN_USO)
          sudo systemctl stop ModemManager.service; sudo systemctl mask ModemManager.service"
fi

ssh -t "wallens@$PI" "set -e; sudo -v; $REMOTO
  for u in ModemManager unattended-upgrades apt-daily-upgrade.timer snapd wallens ssh wpa_supplicant; do
    printf '%-24s %s / %s\n' \$u \"\$(systemctl is-enabled \$u 2>&1)\" \"\$(systemctl is-active \$u 2>&1)\"; done"
