#!/usr/bin/env bash
# Run on the Radxa host. Starts only the dashboard and its LAN name publisher.
set -eo pipefail
argo_boot_ws=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
if [[ -f /.dockerenv ]]; then
  echo 'Radxa 호스트에서 실행하세요: bash ~/argo_ws/scripts/install_web_autostart.sh' >&2
  exit 1
fi
if [[ "$argo_boot_ws" != "$HOME/argo_ws" ]]; then
  echo '현재 서비스 템플릿은 ~/argo_ws 설치를 사용합니다.' >&2
  exit 1
fi
docker inspect argo_dev >/dev/null
/usr/bin/python3 -c 'import dbus; from gi.repository import GLib'
loginctl enable-linger "$(id -un)"
mkdir -p "$HOME/.config/systemd/user"
install -m 644 "$argo_boot_ws/scripts/web_control/argo-web.service" "$HOME/.config/systemd/user/"
install -m 644 "$argo_boot_ws/scripts/web_control/argo-web-name.service" "$HOME/.config/systemd/user/"
systemctl --user daemon-reload
systemctl --user enable argo-web.service argo-web-name.service
if ! systemctl --user is-active --quiet argo-web.service; then
  # Hand over an existing manually started web server. Detached ROS jobs survive.
  if [[ "$(docker inspect argo_dev --format '{{.State.Running}}')" == true ]]; then
    docker exec argo_dev python3 /root/argo_ws/scripts/web_control/server.py --stop
    sleep 2
  fi
fi
systemctl --user start argo-web-name.service argo-web.service
echo '부팅 자동 실행 등록 완료: http://argo.local:8088'
echo '접속 코드/개인 북마크: argo 컨테이너에서 zweb'
