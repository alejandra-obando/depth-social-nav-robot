#!/usr/bin/env bash
# From the PC: the Pi makes its own WiFi ("Wallens", 5 GHz channel 36) and this PC joins it directly,
# without the university network (the exam rules forbid it; and its router changes channel by itself).
#   software/scripts/hotspot.sh instalar   ONCE, while the Pi is on LABORATORIOS (asks the Pi's sudo password):
#                                          installs hostapd, the helper wallens-hotspot and a random password
#   software/scripts/hotspot.sh on         Pi -> hotspot; this PC joins "Wallens" (the PC loses internet,
#                                          unless it also has an Ethernet cable)
#   software/scripts/hotspot.sh parcial    like "on" but FIXED, for a room without any WiFi: the hotspot also
#                                          starts every time the Pi boots and never goes back by itself
#   software/scripts/hotspot.sh unirse     only this PC joins "Wallens" (the Pi is already in "parcial" mode,
#                                          e.g. just switched on where there is no signal) and waits for odometry
#   software/scripts/hotspot.sh off        Pi back to LABORATORIOS (also ends "parcial"); this PC back to the
#                                          network it was on
#   software/scripts/hotspot.sh estado     mode of the Pi and connected devices
# Safety with "on": the hotspot is never started at boot (rebooting the Pi = back to LABORATORIOS), and if
# nobody joins it within 3 minutes, the Pi goes back to LABORATORIOS by itself.
# Safety with "parcial": if hostapd cannot start at boot, the Pi goes back to LABORATORIOS.
# In the hotspot the Pi is 10.42.0.1 (pi-ip.sh finds it), so deploy.sh, probar.sh and v2.sh work the same.
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
PERFIL=Wallens                                 # NetworkManager profile on this PC
PREVIA=~/.cache/wallens/pc-wifi                # network this PC was on before "on"
HOTSPOT_PI=10.42.0.1

pi() { echo "wallens@${WALLENS_IP:-$("$HERE/pi-ip.sh")}"; }
anterior() { nmcli -t -f NAME,TYPE connection show --active | awk -F: '$2=="802-11-wireless"{print $1; exit}'; }

instalador() {   # runs on the Pi as root
cat <<'INSTALADOR'
set -e
apt-get install -y hostapd
systemctl disable --now hostapd 2>/dev/null || true
systemctl mask hostapd                       # we start our own one, only on "on"
mkdir -p /etc/wallens
if [ ! -f /etc/wallens/hostapd.conf ]; then
  CLAVE=$(tr -dc 'a-z0-9' < /dev/urandom | head -c 12)
  cat > /etc/wallens/hostapd.conf <<CONF
interface=wlan0
driver=nl80211
ssid=Wallens
country_code=CO
ieee80211d=1
hw_mode=a
channel=36
ieee80211n=1
ieee80211ac=1
wmm_enabled=1
auth_algs=1
wpa=2
wpa_key_mgmt=WPA-PSK
rsn_pairwise=CCMP
wpa_passphrase=$CLAVE
ctrl_interface=/run/hostapd
CONF
  chmod 600 /etc/wallens/hostapd.conf
  printf 'SSID=Wallens\nCLAVE=%s\n' "$CLAVE" > /etc/wallens/hotspot.env
  chown root:wallens /etc/wallens/hotspot.env
  chmod 640 /etc/wallens/hotspot.env
fi

cat > /usr/local/sbin/wallens-hotspot <<'AYUDANTE'
#!/usr/bin/env bash
# wallens-hotspot on|off|estado   (installed by software/scripts/hotspot.sh instalar)
set -u
RED=/run/systemd/network/05-wallens-hotspot.network    # sorts before netplan's 10-netplan-wlan0.network
FIJO=/etc/wallens/hotspot-fijo                          # "parcial": hotspot at every boot, no guard
reiniciar_ros() {
  # The ROS base (wallens: odometry, LiDAR) keeps announcing the IP it started with: after the Pi changes
  # network, robot_core no longer receives odometry and the robot does not move (test of 1 Dec, 14:34).
  # Wait for the new address on wlan0, then restart it (only if it was running).
  for _ in $(seq 15); do ip -4 addr show wlan0 | grep -q 'inet ' && break; sleep 1; done
  systemctl --no-block try-restart wallens     # never wait: at boot it could block the start-up
}
case "${1:-estado}" in
  parcial)
    touch "$FIJO"
    systemctl stop wallens-hotspot-guardia.timer 2>/dev/null || true
    systemctl is-active -q wallens-hostapd && { logger -t wallens-hotspot "hotspot now fixed (parcial)"; exit 0; }
    systemctl reset-failed wallens-hotspot-cambio 2>/dev/null || true
    exec systemd-run --quiet --on-active=1 --unit=wallens-hotspot-cambio /usr/local/sbin/wallens-hotspot _on ;;
  on|off)     # detached: the ssh that asked for it dies when the Pi changes network
    [ "$1" = off ] && rm -f "$FIJO"
    systemctl reset-failed wallens-hotspot-cambio 2>/dev/null || true
    exec systemd-run --quiet --on-active=1 --unit=wallens-hotspot-cambio /usr/local/sbin/wallens-hotspot "_$1" ;;
  arranque)   # wallens-hotspot-arranque.service, at every boot
    [ -f "$FIJO" ] || exit 0
    logger -t wallens-hotspot "parcial mode: starting the hotspot at boot"
    exec /usr/local/sbin/wallens-hotspot _on ;;
  _on)
    systemctl is-active -q wallens-hostapd && exit 0
    systemctl reset-failed wallens-hostapd wallens-hotspot-guardia 2>/dev/null || true
    # guard ("on" only): if nobody joins in 3 min (or hostapd failed), back to LABORATORIOS
    [ -f "$FIJO" ] || systemd-run --quiet --on-active=180 --unit=wallens-hotspot-guardia /usr/local/sbin/wallens-hotspot guardia
    systemctl stop netplan-wpa-wlan0.service
    printf '[Match]\nName=wlan0\n[Network]\nAddress=10.42.0.1/24\nDHCPServer=yes\nConfigureWithoutCarrier=yes\nLinkLocalAddressing=no\n[DHCPServer]\nPoolOffset=10\nPoolSize=100\nEmitDNS=no\nEmitRouter=no\n' > "$RED"
    networkctl reload
    systemd-run --quiet --unit=wallens-hostapd -p Restart=on-failure -p RestartSec=2 \
      /usr/sbin/hostapd /etc/wallens/hostapd.conf
    sleep 2
    networkctl reconfigure wlan0
    sleep 3
    if ! systemctl is-active -q wallens-hostapd; then
      logger -t wallens-hotspot "hostapd did not start: back to LABORATORIOS"
      exec /usr/local/sbin/wallens-hotspot _off
    fi
    reiniciar_ros
    logger -t wallens-hotspot "hotspot on$([ -f "$FIJO" ] && echo ' (parcial: fixed)')" ;;
  _off)
    systemctl stop wallens-hotspot-guardia.timer wallens-hostapd 2>/dev/null || true
    rm -f "$RED"
    networkctl reload
    systemctl start netplan-wpa-wlan0.service
    sleep 2
    networkctl reconfigure wlan0
    reiniciar_ros
    logger -t wallens-hotspot "back to the university WiFi" ;;
  guardia)
    if [ -z "$(iw dev wlan0 station dump 2>/dev/null)" ]; then
      logger -t wallens-hotspot "nobody joined the hotspot in 3 min: back to LABORATORIOS"
      exec /usr/local/sbin/wallens-hotspot _off
    fi ;;
  estado)
    if systemctl is-active -q wallens-hostapd; then
      echo "mode: HOTSPOT$([ -f "$FIJO" ] && echo ' FIXED (parcial: also at boot)') (Pi 10.42.0.1), connected devices: $(iw dev wlan0 station dump | grep -c '^Station')"
    else
      echo "mode: university WiFi"; iw dev wlan0 link | grep -E 'SSID|signal' || echo "not connected"
    fi ;;
  *) echo "usage: wallens-hotspot on|parcial|off|estado"; exit 2 ;;
esac
AYUDANTE
chmod 755 /usr/local/sbin/wallens-hotspot
cat > /etc/systemd/system/wallens-hotspot-arranque.service <<'UNIDAD'
[Unit]
Description=Wallens hotspot at boot (only in parcial mode: /etc/wallens/hotspot-fijo)
After=systemd-networkd.service netplan-wpa-wlan0.service
Wants=systemd-networkd.service
[Service]
Type=oneshot
ExecStart=/usr/local/sbin/wallens-hotspot arranque
[Install]
WantedBy=multi-user.target
UNIDAD
systemctl daemon-reload
systemctl enable wallens-hotspot-arranque.service
echo 'wallens ALL=(root) NOPASSWD: /usr/local/sbin/wallens-hotspot' > /etc/sudoers.d/wallens-hotspot
chmod 440 /etc/sudoers.d/wallens-hotspot
visudo -cf /etc/sudoers.d/wallens-hotspot
echo "OK: hotspot installed (not started)."
INSTALADOR
}

case "${1:-estado}" in
  instalar)
    PI=$(pi)
    instalador | ssh "$PI" "cat > /tmp/instalar-hotspot.sh"
    echo "== installing on $PI (asks the Pi's sudo password)"
    ssh -t "$PI" "sudo bash /tmp/instalar-hotspot.sh; rm -f /tmp/instalar-hotspot.sh" ;;
  on|parcial)
    MODO=$1
    PI=$(pi)
    if [ "${PI#wallens@}" = "$HOTSPOT_PI" ]; then
      if [ "$MODO" = parcial ]; then ssh -n "$PI" "sudo -n /usr/local/sbin/wallens-hotspot parcial" && echo "hotspot now FIXED (parcial)"
      else echo "already on the hotspot"; fi
      exit 0
    fi
    ENV=$(ssh -n "$PI" cat /etc/wallens/hotspot.env) || { echo "run first: $0 instalar" >&2; exit 1; }
    SSID=$(sed -n 's/^SSID=//p' <<< "$ENV"); CLAVE=$(sed -n 's/^CLAVE=//p' <<< "$ENV")
    nmcli -t -f NAME connection show | grep -qx "$PERFIL" || nmcli connection add type wifi con-name "$PERFIL" ssid "$SSID" >/dev/null
    nmcli connection modify "$PERFIL" 802-11-wireless.ssid "$SSID" wifi-sec.key-mgmt wpa-psk wifi-sec.psk "$CLAVE" \
      ipv4.method auto ipv4.never-default yes ipv6.method disabled connection.autoconnect no 802-11-wireless.powersave 2
    mkdir -p "$(dirname "$PREVIA")"; anterior > "$PREVIA" || true
    ssh -n "$PI" "sudo -n /usr/local/sbin/wallens-hotspot $MODO" \
      || { echo "the Pi refused: run first $0 instalar (again, to get the parcial mode)" >&2; exit 1; }
    echo "Pi switching to the hotspot; joining \"$SSID\" from this PC (up to 60 s)..."
    for _ in $(seq 12); do
      sleep 5
      if nmcli connection up "$PERFIL" >/dev/null 2>&1; then
        echo "OK: this PC is on \"$SSID\"; the Pi is $HOTSPOT_PI."
        ssh -n -o ConnectTimeout=5 "wallens@$HOTSPOT_PI" "sudo -n /usr/local/sbin/wallens-hotspot estado" || true
        echo "Waiting for the ROS base (odometry) after its restart, up to 60 s..."
        if ssh -n "wallens@$HOTSPOT_PI" 'source ~/wallens/scripts/ros-env.sh >/dev/null 2>&1
             for _ in $(seq 6); do timeout 10 ros2 topic echo --once odometry/filtered >/dev/null 2>&1 && exit 0; done; exit 1'; then
          echo "OK: odometry arrives. Ready: software/scripts/probar.sh real <name> [--nube]"
        else
          echo "WARNING: no odometry from the ROS base: the robot will not move. Try: ssh wallens@$HOTSPOT_PI sudo -n systemctl restart wallens" >&2
        fi
        exit 0
      fi
    done
    if [ "$MODO" = parcial ]; then
      echo "Could not join yet. The Pi stays in the hotspot (parcial): try $0 unirse" >&2; exit 1
    fi
    echo "Could not join. The Pi goes back to LABORATORIOS by itself within 3 min; this PC goes back now." >&2
    [ -s "$PREVIA" ] && nmcli connection up "$(cat "$PREVIA")" >/dev/null || true
    exit 1 ;;
  unirse)
    nmcli -t -f NAME connection show | grep -qx "$PERFIL" || { echo "this PC has no \"$PERFIL\" profile: run $0 parcial once in the lab" >&2; exit 1; }
    A=$(anterior || true); [ "$A" = "$PERFIL" ] || { mkdir -p "$(dirname "$PREVIA")"; echo "$A" > "$PREVIA"; }
    echo "joining \"$PERFIL\" (the Pi needs ~1 min after switching it on)..."
    for i in $(seq 24); do
      if nmcli connection up "$PERFIL" >/dev/null 2>&1; then
        echo "OK: this PC is on \"$PERFIL\"; the Pi is $HOTSPOT_PI."
        ssh -n -o ConnectTimeout=5 "wallens@$HOTSPOT_PI" "sudo -n /usr/local/sbin/wallens-hotspot estado" || true
        echo "Waiting for the ROS base (odometry), up to 60 s..."
        if ssh -n "wallens@$HOTSPOT_PI" 'source ~/wallens/scripts/ros-env.sh >/dev/null 2>&1
             for _ in $(seq 6); do timeout 10 ros2 topic echo --once odometry/filtered >/dev/null 2>&1 && exit 0; done; exit 1'; then
          echo "OK: odometry arrives. Ready: software/scripts/probar.sh real <name> --nube"
        else
          echo "WARNING: no odometry: ssh wallens@$HOTSPOT_PI   then   sudo systemctl restart wallens" >&2
        fi
        exit 0
      fi
      echo "  \"$PERFIL\" not visible yet ($i/24)"; sleep 5
    done
    echo "the \"$PERFIL\" network did not appear in 2 min: is the robot on? was \"parcial\" done in the lab?" >&2
    exit 1 ;;
  off)
    ssh -n -o ConnectTimeout=5 "wallens@$HOTSPOT_PI" "sudo -n /usr/local/sbin/wallens-hotspot off" \
      || { echo "the Pi is not reachable at $HOTSPOT_PI (is this PC on the hotspot?)" >&2; exit 1; }
    echo "Pi going back to the university WiFi."
    sleep 3
    if [ -s "$PREVIA" ]; then nmcli connection up "$(cat "$PREVIA")" >/dev/null && echo "This PC is back on $(cat "$PREVIA")."; fi
    echo "In ~20 s software/scripts/pi-ip.sh finds the Pi again." ;;
  estado)
    ssh -n -o ConnectTimeout=5 "$(pi)" "sudo -n /usr/local/sbin/wallens-hotspot estado" ;;
  *) echo "usage: $0 instalar|on|parcial|unirse|off|estado" >&2; exit 2 ;;
esac
