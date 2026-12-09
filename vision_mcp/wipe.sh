#!/bin/zsh
# Removes everything listed in INSTALL_MANIFEST.md.
# Without arguments it only prints what it would do. Pass --yes to do it.
# Project source files (scripts, Containerfile, this file) are left in place.

set -u
HERE="${0:A:h}"
DO=0
[[ "${1:-}" == "--yes" ]] && DO=1

run() {
  if (( DO )); then
    echo "+ $*"
    "$@" || echo "  (failed, continuing)"
  else
    echo "would run: $*"
  fi
}

echo "== Project-local installs =="
for d in .deps .venv .cache __pycache__; do
  if [[ -e "$HERE/$d" ]]; then
    run rm -rf "$HERE/$d"
  else
    echo "absent: $HERE/$d"
  fi
done

echo "== Homebrew packages installed for this project =="
for pkg in pkgconf; do
  if brew list --versions "$pkg" >/dev/null 2>&1; then
    users=$(brew uses --installed "$pkg" 2>/dev/null | tr '\n' ' ')
    if [[ -n "${users// /}" ]]; then
      echo "skipping $pkg: now needed by: $users"
    else
      run brew uninstall "$pkg"
    fi
  else
    echo "absent: $pkg"
  fi
done

echo "== Podman images =="
if podman info >/dev/null 2>&1; then
  for img in localhost/kinect2:latest docker.io/library/ubuntu:24.04; do
    if podman image exists "$img"; then
      run podman rmi "$img"
    else
      echo "absent: $img"
    fi
  done
  echo "note: untagged build leftovers can be cleared with: podman image prune"
else
  echo "podman machine is not running; start it (podman machine start) and re-run to remove:"
  echo "  localhost/kinect2:latest  docker.io/library/ubuntu:24.04"
fi

echo "== Claude Code MCP registration =="
if command -v claude >/dev/null 2>&1 && claude mcp get kinect >/dev/null 2>&1; then
  run claude mcp remove kinect
else
  echo "absent: kinect (in the scope visible from this folder; check other scopes with: claude mcp list)"
fi

(( DO )) || echo "\nDry run only. Re-run with --yes to remove."
