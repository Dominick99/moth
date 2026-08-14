# Moving-car interception prototype

This headless prototype contains a moving car, a PyFlyt quadcopter, synthetic
bounding-box detection, and a rule-based visual steering controller. The
controller lives in the project-level `steering` package so another simulator
can reuse it later.

Each run writes `artifacts/overview.mp4` and `artifacts/drone_view.mp4`. The
second video shows the simulated detection as a green bounding box. Generated
artifacts are ignored by Git. Pass `--no-record` to disable recording.

From the repository root, run:

```sh
docker compose run --rm pybullet
```

Rebuild the image after changing `Dockerfile` or `requirements.txt`:

```sh
docker compose build pybullet
```

The Docker simulation uses PyBullet's `DIRECT` mode and prints bounding boxes,
steering commands, and the interception result. For a local graphical run use
`python -m simulations.pybullet_sim.simulation --gui` after installing the
requirements.
