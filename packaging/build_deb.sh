#!/bin/bash
set -euo pipefail

if [ $# -lt 6 ] || [ $# -gt 7 ]; then
  echo "usage: $0 <package> <conflicts> <image> <version> <arch> <out-dir> [src-dir]" >&2
  exit 2
fi
PKG=$1 CONFLICTS=$2 IMAGE=$3 VERSION=$4 ARCH=$5 OUT=$6 SRC=${7:-}
HERE=$(cd "$(dirname "$0")" && pwd)
ROOT=$(mktemp -d)
trap 'rm -rf "$ROOT"' EXIT
chmod 755 "$ROOT"

NAV=$ROOT/opt/nav
mkdir -p "$ROOT/DEBIAN" "$NAV"
cp -a /opt/nav/install "$NAV/install"
cp -a "$HERE/nav/scripts" "$HERE/nav/config" "$HERE/nav/systemd" "$NAV/"
echo "NAV_IMAGE=$IMAGE" > "$NAV/config/image.env"
if [ -n "$SRC" ]; then
  tar -C "$(dirname "$SRC")" --exclude=.git --exclude=.gitmodules -cf - "$(basename "$SRC")" | tar -C "$NAV" -xf -
fi
chmod -R u+rwX,go+rX,go-w "$NAV"
chmod 755 "$NAV/scripts/"*.sh
install -m 755 "$HERE/debian/postinst" "$HERE/debian/prerm" "$HERE/debian/postrm" "$ROOT/DEBIAN/"
cat > "$ROOT/DEBIAN/control" <<CONTROL
Package: $PKG
Version: $VERSION
Architecture: $ARCH
Maintainer: twilgrove <twilgrove@users.noreply.github.com>
Conflicts: $CONFLICTS
Replaces: $CONFLICTS
Installed-Size: $(du -sk "$ROOT" | cut -f1)
Description: nav stack in a container ($IMAGE)
CONTROL

mkdir -p "$OUT"
dpkg-deb --root-owner-group --build "$ROOT" "$OUT/${PKG}_${VERSION}_${ARCH}.deb"
