# Minimal PyBullet simulation

This example runs a headless PyBullet simulation in Docker. It loads a ground
plane and a small box, advances physics for one simulated second, and prints
the box's starting and ending positions.

From the repository root, run:

```sh
docker compose run --rm pybullet
```

Rebuild the image after changing `Dockerfile` or `requirements.txt`:

```sh
docker compose build pybullet
```

The simulation uses PyBullet's `DIRECT` connection mode, so it does not open a
graphical window.
