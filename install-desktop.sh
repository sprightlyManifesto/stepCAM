#!/bin/sh
# Add stepCAM to the Linux desktop (app grid, dock icon, "Open with" for
# STEP files) for the current user: writes
#   ~/.local/share/applications/stepCAM.desktop
#   ~/.local/share/icons/hicolor/{scalable,256x256}/apps/stepcam.{svg,png}
#
#   ./install-desktop.sh [path/to/stepcam]   (default: target/release/stepcam)
#   ./install-desktop.sh --uninstall
set -eu

here=$(cd "$(dirname "$0")" && pwd)
data=${XDG_DATA_HOME:-$HOME/.local/share}
apps=$data/applications
icons=$data/icons/hicolor
desktop=$apps/stepCAM.desktop

refresh() {
    command -v update-desktop-database >/dev/null 2>&1 && update-desktop-database "$apps" 2>/dev/null || true
    command -v gtk-update-icon-cache >/dev/null 2>&1 && gtk-update-icon-cache -q -t "$icons" 2>/dev/null || true
}

if [ "${1:-}" = "--uninstall" ]; then
    rm -f "$desktop" "$icons/scalable/apps/stepcam.svg" "$icons/256x256/apps/stepcam.png"
    refresh
    echo "Removed stepCAM from the desktop."
    exit 0
fi

bin=${1:-$here/target/release/stepcam}
if [ ! -x "$bin" ]; then
    echo "No stepcam program at $bin: build it with 'cargo build --release', or give its path." >&2
    exit 1
fi
bin=$(cd "$(dirname "$bin")" && pwd)/$(basename "$bin")

mkdir -p "$apps" "$icons/scalable/apps" "$icons/256x256/apps"
cp "$here/assets/stepcam.svg" "$icons/scalable/apps/stepcam.svg"
cp "$here/assets/stepcam.png" "$icons/256x256/apps/stepcam.png"

# StartupWMClass must match the window's app id (stepCAM, set in main.rs)
cat > "$desktop" <<DESKTOP
[Desktop Entry]
Type=Application
Name=stepCAM
GenericName=CAM / G-code generator
Comment=Mill STEP models: facing, pocketing, profiling, roughing, engraving and thread milling
Exec="$bin" %f
Icon=stepcam
Terminal=false
StartupWMClass=stepCAM
Categories=Graphics;Engineering;
MimeType=model/step;application/step;
Keywords=CNC;CAM;G-code;mill;STEP;
DESKTOP

refresh
echo "Installed $desktop"
echo "  runs $bin"
echo "Open stepCAM from the app grid (or pin it to the dock); restart it if it is running."
