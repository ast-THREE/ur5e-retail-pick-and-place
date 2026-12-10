#!/usr/bin/env bash
# Run from a normal host terminal, as your regular user.
# Installs Docker Engine from Docker's official Ubuntu repository.
set -Eeuo pipefail

if (( EUID == 0 )); then
  echo "Run this script as your regular user; it invokes sudo where needed." >&2
  exit 1
fi
if [[ $(awk '/^NoNewPrivs:/ {print $2}' /proc/self/status) == 1 ]]; then
  echo "This process cannot use sudo. Run this script in your normal desktop terminal." >&2
  exit 1
fi

source /etc/os-release
if [[ ${ID:-} != ubuntu ]]; then
  echo "This installer is for Ubuntu. See https://docs.docker.com/engine/install/" >&2
  exit 1
fi

wait_for_apt() {
  local started=$SECONDS
  if command -v fuser >/dev/null 2>&1; then
    while sudo fuser /var/lib/dpkg/lock-frontend /var/lib/dpkg/lock \
      /var/lib/apt/lists/lock /var/cache/apt/archives/lock >/dev/null 2>&1; do
      if (( SECONDS - started > 600 )); then
        echo "Package manager is still busy after 10 minutes. Let the other installation finish and rerun." >&2
        exit 1
      fi
      echo "Waiting for Ubuntu's other package-manager process..."
      sleep 5
    done
  fi
}

host_apt() {
  wait_for_apt
  sudo apt-get -o DPkg::Lock::Timeout=300 "$@"
}

if ! command -v docker >/dev/null 2>&1 || ! docker compose version >/dev/null 2>&1; then
  host_apt update
  host_apt install -y ca-certificates curl acl
  sudo install -m 0755 -d /etc/apt/keyrings
  install_tmp=$(mktemp -d)
  trap 'rm -rf "$install_tmp"' EXIT
  curl --fail --location --retry 3 https://download.docker.com/linux/ubuntu/gpg \
    --output "$install_tmp/docker.asc"
  sudo install -m 0644 "$install_tmp/docker.asc" /etc/apt/keyrings/docker.asc
  cat > "$install_tmp/docker.sources" <<EOF
Types: deb
URIs: https://download.docker.com/linux/ubuntu
Suites: ${UBUNTU_CODENAME:-$VERSION_CODENAME}
Components: stable
Architectures: $(dpkg --print-architecture)
Signed-By: /etc/apt/keyrings/docker.asc
EOF
  sudo install -m 0644 "$install_tmp/docker.sources" /etc/apt/sources.list.d/docker.sources
  host_apt update
  host_apt install -y docker-ce docker-ce-cli containerd.io docker-buildx-plugin docker-compose-plugin
fi

sudo systemctl enable --now docker
sudo usermod -aG docker "$(id -un)"
# The new docker-group membership takes effect after logging in again.
# Give this user equivalent access to the current socket so this already-open
# Codex session can continue. This per-user ACL lasts until the socket is recreated.
sudo setfacl -m "u:$(id -un):rw" /var/run/docker.sock
docker version
docker compose version
echo "Docker is ready. Return to Codex; no logout is needed for this session."
