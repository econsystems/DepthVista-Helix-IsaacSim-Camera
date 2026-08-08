#!/usr/bin/env python3
"""Add (or remove) the e-con extension as a dependency of Isaac Sim's Full .kit apps.

The .kit files are read fresh from disk on every launch, so a [dependencies] entry there
auto-loads the extension reliably (the persistent user config does not, on Isaac Sim 5.1).

Usage:
    patch_kit.py <isaac_apps_dir> <ext_name> [--uninstall]

Idempotent. A one-time <kit>.bak is written before the first edit. --uninstall removes only this
extension's line, so dependencies added by other extensions stay.
"""
import glob
import os
import sys


def kit_files(appdir: str) -> list:
    return sorted(glob.glob(os.path.join(appdir, "isaacsim.exp.full*.kit")))


def install(appdir: str, ext: str) -> int:
    kits = kit_files(appdir)
    if not kits:
        print(f"[WARN] no isaacsim.exp.full*.kit found in {appdir}")
        return 1
    for kit in kits:
        s = open(kit).read()
        if ext in s:
            print(f"[INFO] already enabled in {os.path.basename(kit)}")
            continue
        if not os.path.exists(kit + ".bak"):
            open(kit + ".bak", "w").write(s)
        out, done = [], False
        for line in s.splitlines(keepends=True):
            out.append(line)
            if not done and line.strip() == "[dependencies]":
                out.append(f'"{ext}" = {{}}  # e-con DepthVista Helix iToF camera menu\n')
                done = True
        if done:
            open(kit, "w").write("".join(out))
            print(f"[INFO] enabled in {os.path.basename(kit)} (autoload on every launch)")
        else:
            print(f"[WARN] no [dependencies] section in {os.path.basename(kit)} — skipped")
    return 0


def uninstall(appdir: str, ext: str) -> int:
    # Remove only this extension's dependency line: other extensions may have added theirs since the
    # backup was taken. The backup is deleted once the .kit matches it again.
    for kit in kit_files(appdir):
        lines = open(kit).read().splitlines(keepends=True)
        kept = [ln for ln in lines if not ln.strip().startswith(f'"{ext}"')]
        s = "".join(kept)
        if len(kept) != len(lines):
            open(kit, "w").write(s)
            print(f"[INFO] removed {ext} from {os.path.basename(kit)}")
        else:
            print(f"[INFO] {ext} was not enabled in {os.path.basename(kit)}")
        if os.path.exists(kit + ".bak") and open(kit + ".bak").read() == s:
            os.remove(kit + ".bak")
    return 0


if __name__ == "__main__":
    if len(sys.argv) < 3:
        print(__doc__)
        sys.exit(2)
    appdir, ext = os.path.expanduser(sys.argv[1]), sys.argv[2]
    sys.exit(uninstall(appdir, ext) if "--uninstall" in sys.argv[3:] else install(appdir, ext))
