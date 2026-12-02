#!/usr/bin/env bash
# Switches off on the Pi the Ubuntu services the robot does not use (see docs/architecture_v2.md, "Services").
#   bash software/scripts/pi-services.sh            -> disable
#   bash software/scripts/pi-services.sh revert     -> enable them again
# Asks for the Pi's sudo password once. Does not touch wallens, ssh or the WiFi.
set -euo pipefail
PI=${WALLENS_IP:-11.11.41.16}

# Automatic updates: they can take CPU, disk and network in the middle of the exam.
UPDATES="unattended-upgrades.service apt-daily.timer apt-daily-upgrade.timer fwupd-refresh.timer
 update-notifier-download.timer update-notifier-motd.timer motd-news.timer man-db.timer"
# Unused on the robot (only snapd installed as a snap; no VM, iSCSI, LVM or external disks).
UNUSED="snapd.service snapd.socket snapd.apparmor.service snapd.autoimport.service snapd.core-fixup.service
 snapd.recovery-chooser-trigger.service snapd.seeded.service open-vm-tools.service vgauth.service
 multipathd.service multipathd.socket open-iscsi.service iscsid.socket lvm2-monitor.service udisks2.service
 apport.service pollinate.service ubuntu-advantage.service lttng-sessiond.service"

if [ "${1:-}" = revert ]; then
  REMOTE="sudo systemctl unmask ModemManager.service && sudo systemctl enable --now ModemManager.service
          sudo systemctl enable --now $(echo $UPDATES $UNUSED)"
else
  # ModemManager probes the USB serial ports (the robot's CP210x and CH340): it is masked.
  REMOTE="sudo systemctl disable --now $(echo $UPDATES $UNUSED)
          sudo systemctl stop ModemManager.service; sudo systemctl mask ModemManager.service"
fi

ssh -t "wallens@$PI" "set -e; sudo -v; $REMOTE
  for u in ModemManager unattended-upgrades apt-daily-upgrade.timer snapd wallens ssh wpa_supplicant; do
    printf '%-24s %s / %s\n' \$u \"\$(systemctl is-enabled \$u 2>&1)\" \"\$(systemctl is-active \$u 2>&1)\"; done"
