# Procedure Document

## Prerequisites
Python 3.12, Eclipse SUMO (including netconvert and sumo-gui), Git and a terminal. Set SUMO_HOME to the SUMO installation directory.

## Setup
```bash
git clone https://github.com/arundhatihaveri/Emergency-Vehicle-Route-Optimization-V2X.git
cd Emergency-Vehicle-Route-Optimization-V2X
python -m pip install -r requirements.txt
python run_simulation.py
```
On Windows, RUN_V2X.bat is an alternative launcher after installation.

## Methodology
1. Generate the SUMO network from nodes.xml and edges.xml using netconvert.
2. Initialize three ambulances and ordinary traffic through TraCI.
3. Select automatic incident mode or manual dispatch mode.
4. In automatic mode, stage an incident on E_F and compare legal routes from available ambulance approach edges. In manual mode, select an ambulance and destination node.
5. Use Dijkstra's algorithm with road length as the weight; dispatch the selected ambulance.
6. Advance the simulation in 0.5-second steps, request yielding from nearby traffic, and monitor the ambulance.
7. Mark arrival in green when the target position threshold is reached, or stop at the step limit.
8. Record the result in a mode-specific CSV file.

V2X messages and edge decisions are simulated in software; no physical radio is required.
