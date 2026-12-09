# Installation manifest

Everything this project put on the machine, so it can be removed afterwards.
`./wipe.sh` shows what would be removed; `./wipe.sh --yes` removes it.

Rule for this project: anything new goes inside this folder (`.deps/`, `.venv/`,
`.cache/`). Anything installed outside it must be listed under "Outside the
project folder" below and added to `wipe.sh`.

## Outside the project folder

| What | Where | Installed | Remove with |
|---|---|---|---|
| Homebrew `pkgconf` 3.0.11 | `/opt/homebrew/Cellar/pkgconf` | 2026-12-09 | `brew uninstall pkgconf` |
| Claude Code MCP registration `kinect` (only once you run `claude mcp add`) | Claude Code config | by you | `claude mcp remove kinect` |
| Podman image `localhost/kinect2:latest` | inside `podman-machine-default` VM | 2026-12-09 | `podman rmi localhost/kinect2:latest` |
| Podman image `docker.io/library/ubuntu:24.04` | inside `podman-machine-default` VM | 2026-12-09 | `podman rmi docker.io/library/ubuntu:24.04` |

Notes:
- The podman build also left untagged intermediate images in the VM. The VM had
  never been started before 2026-12-09, so at that point every image in it came
  from this project. `podman image prune` clears the untagged ones.
- Homebrew `glfw` was installed on 2026-12-09 and uninstalled the same day, once the
  driver was rebuilt without OpenGL.
- The `podman-machine-default` VM itself existed before the project (created
  2026-11-17) and is not removed.

## Inside the project folder

| What | Where |
|---|---|
| libfreenect2 source + build tree (commit `fd64c5d`) | `.deps/libfreenect2/` |
| libfreenect2 install prefix (library, headers) | `.deps/freenect2/` |
| Python bridge library `libk2shim.dylib` | `.deps/build/` |
| Python virtual environment (torch, ultralytics, opencv; about 1 GB) | `.venv/` |
| Package download cache (uv), Ultralytics settings, model weights `yolo11n.pt` (about 1 GB) | `.cache/` |
| Python bytecode | `__pycache__/` |

## Already present before the project (not removed)

Homebrew `cmake`, `libusb` 1.0.30, `jpeg-turbo` 3.2.1, `podman`, `krunkit`;
Xcode Command Line Tools; `uv` and its Python 3.13 interpreter under
`~/vpath-standalone/uv/`.
