# Emergency Vehicle Route Optimization using V2X Communication

Senior Design Project | Traffic simulation prototype

## Overview
Emergency vehicles can experience delays due to congestion and inefficient routing. This project explores edge-based route selection and simulated vehicle-to-everything (V2X) warnings using Python, SUMO and TraCI.

## Features
- Dijkstra-based shortest legal route selection.
- Automatic dispatch for a staged incident.
- Manual ambulance and destination selection.
- Simulated V2I and V2V warnings and traffic yielding requests.
- CSV logging of arrival status, route distance and elapsed time.

## Architecture
```mermaid
flowchart TD
 A[Select mode] --> B{Automatic or manual}
 B -->|Automatic| C[Stage incident and evaluate ambulances]
 B -->|Manual| D[Select ambulance and destination]
 C --> E[Calculate legal route]
 D --> E
 E --> F[Dispatch ambulance in SUMO]
 F --> G[Monitor movement and issue simulated warnings]
 G --> H{Arrived or step limit?}
 H -->|No| G
 H -->|Yes| I[Save CSV results]
```

## Installation
Install Python 3.12 and Eclipse SUMO, including sumo-gui and netconvert. Set SUMO_HOME to your SUMO installation directory.

```bash
git clone https://github.com/arundhatihaveri/Emergency-Vehicle-Route-Optimization-V2X.git
cd Emergency-Vehicle-Route-Optimization-V2X
python -m pip install -r requirements.txt
python run_simulation.py
```

On Windows you may also double-click RUN_V2X.bat. Select mode 1 or 2 when prompted.

## Files
| File | Purpose |
| --- | --- |
| run_simulation.py | Routing, dispatch, traffic simulation and result logging |
| nodes.xml | Junction and parking coordinates |
| edges.xml | Directed road network |
| RUN_V2X.bat | Windows launcher |
| requirements.txt | Python dependencies |

## Results and limitations
The program generates results_accident.csv or results_manual.csv. Check the arrived field before reporting a successful run. This is a simulation, not a physical V2X radio implementation or a production emergency controller. Junction delays can prevent arrival; end-to-end success and response-time improvements have not been independently validated.

## Acknowledgments
The project development used SUMO and TraCI and drew on the reference project [Edge-Based V2X Efficient Traffic Emergency Responding Protocol](https://github.com/Vamsidhar-Muppagowni/EDGE-BASED-V2X-EFFICIENT-TRAFFIC-EMERGENCY-RESPONDING-PROTOCOL).
