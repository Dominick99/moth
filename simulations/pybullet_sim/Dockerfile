FROM python:3.11-slim

WORKDIR /app

COPY simulations/pybullet_sim/requirements.txt .
RUN pip install --no-cache-dir --requirement requirements.txt

COPY steering/ steering/
COPY simulations/pybullet_sim/ simulations/pybullet_sim/

CMD ["python", "-m", "simulations.pybullet_sim.simulation"]
