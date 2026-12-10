# docker/

| Path | Status | What |
|---|---|---|
| [`orin/`](orin/) | **current** | The car's image: Ubuntu 24.04, ROS 2 Jazzy, built on the Orin from one commit (`tools/f1t build`). See [docs/setup/orin_container.md](../docs/setup/orin_container.md). |
| `Dockerfile.cpu`, `Dockerfile.gpu`, `Dockerfile.jetson-thor`, `entrypoint.jetson.sh` | **legacy** | Development images from the Humble era: Ubuntu 22.04 + ROS 2 Humble, used by `.devcontainer/docker-compose.yml` and described in [docs/setup/README_DOCKER.md](../docs/setup/README_DOCKER.md) and [docs/setup/JETSON.md](../docs/setup/JETSON.md). `main` is Jazzy only: these images no longer build an environment that matches it. Kept for reference; do not start new work from them. |

The legacy files stay where they are because `.devcontainer/docker-compose.yml`
and the two setup pages point at these paths.
