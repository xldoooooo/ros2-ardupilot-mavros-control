#!/bin/bash
# Install or remove the optional Ubuntu AppArmor permission for one SITL launcher.
# Never grant user namespaces to /bin/bash, Python or the system unshare command.
set -euo pipefail
export PATH=/usr/sbin:/usr/bin:/sbin:/bin
name=ros2-ardupilot-sitl
launcher=/usr/local/libexec/$name
policy=/etc/apparmor.d/$name
source_file="$(cd "$(dirname "$0")" && pwd)/sitl/enter_namespace.sh"

# Record the installed copy so a later checkout can remove it without touching local edits.
profile() {
    local digest
    digest=$(sha256sum < "$1")
    cat <<RULE
# $name launcher SHA256 ${digest%% *}
abi <abi/4.0>,
include <tunables/global>
profile $name $launcher flags=(unconfined) {
  userns,
}
RULE
}

fail() { echo "[$name] $*" >&2; exit 1; }

case "${1:-}" in
    --check) bash -n "$source_file"; profile "$source_file" | apparmor_parser -Q -T; exit ;;
    --install|--remove) ;;
    *) echo "Usage: $0 --check | --install | --remove"; exit 2 ;;
esac
[[ $# == 1 && $EUID == 0 && ${SUDO_UID:-0} != 0 && ${SUDO_GID:-0} != 0 ]] ||
    fail "Run with sudo as the desktop user."
[[ -d /etc/apparmor.d && -d /sys/kernel/security/apparmor ]] || fail "AppArmor is unavailable."
[[ ! -L $launcher && ! -L $policy && ! -L /usr/local/libexec ]] || fail "Unexpected symbolic link."

if [[ -e $launcher || -e $policy ]]; then
    [[ -f $launcher && -f $policy && $(stat -c %u:%g:%a "$launcher") == "0:$SUDO_GID:750" &&
       $(stat -c %u:%g:%a "$policy") == "0:0:644" ]] &&
        profile "$launcher" | cmp -s - "$policy" || fail "Existing files differ. Check $launcher and $policy."
    if [[ $1 == --remove ]]; then
        apparmor_parser -R "$policy"
        rm -- "$launcher" "$policy"
        echo "Removed $name."
    else
        cmp -s "$launcher" "$source_file" || fail "Version changed. Run --remove before --install."
        apparmor_parser -r -T "$policy"
    fi
    exit
fi
[[ $1 == --install ]] || exit 0
bash -n "$source_file"
profile "$source_file" | apparmor_parser -Q -T
[[ -d /usr/local/libexec ]] || install -d -m 0755 /usr/local/libexec
[[ $(stat -c %u /usr/local/libexec) == 0 && -z $(find /usr/local/libexec -maxdepth 0 -perm /022) ]] ||
    fail "Untrusted launcher directory."

# No setuid bit or file capabilities. Only the desktop user's group may execute this copy.
trap 'rm -f -- "$launcher" "$policy"' ERR
install -o root -g "$SUDO_GID" -m 0750 "$source_file" "$launcher"
profile "$launcher" | install -o root -g root -m 0644 /dev/stdin "$policy"
apparmor_parser -a -T "$policy"
trap - ERR
echo "Installed $policy for $launcher."
