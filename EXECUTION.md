# Execution Document

## Run 1: Automatic incident
Run `python run_simulation.py` and enter `1`. The program stages an incident on E_F, evaluates available ambulances and dispatches the shortest legal route candidate. Observe the SUMO GUI and terminal dispatch/V2X messages.

## Run 2: Manual dispatch
Restart the program and enter `2`. Enter an ambulance ID (`ambulance0`, `ambulance1`, or `ambulance2`) and a destination node A–I. Observe the route and yielding requests.

## Output
The program writes `results_accident.csv` or `results_manual.csv` after the simulation loop completes. Columns: mode, ambulance, arrived, planned_route_distance_m, response_time_s, route.

An `[ARRIVED]` message and `arrived=True` indicate that the configured arrival threshold was reached. `arrived=False` means the destination was not reached within the simulation limit. The limit is 1200 steps of 0.5 simulated seconds. The planned distance is calculated from the station approach edge, not necessarily the full distance including parking.

## Verification status
These are execution instructions and expected outputs, not certified test results. Full end-to-end runtime validation is pending; junction delays may prevent arrival. No measured response-time improvement is claimed. Capture actual terminal output, SUMO screenshots and generated CSV after running each mode if execution evidence is required.
