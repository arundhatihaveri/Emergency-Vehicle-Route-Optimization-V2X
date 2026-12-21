"""Emergency V2X demonstration for the supplied A-I SUMO network.

Run with Python from this folder. Requires SUMO installed and SUMO_HOME set.
This is a simulation prototype, not a real-world emergency dispatch controller.
"""
import os, sys, time, math, heapq, csv, random, subprocess
from pathlib import Path

BASE = Path(__file__).resolve().parent
os.chdir(BASE)
os.environ.setdefault("SUMO_HOME", r"C:\Program Files\SUMO" if os.name == "nt" else "/usr/share/sumo")
TOOLS = str(Path(os.environ["SUMO_HOME"]) / "tools")
if TOOLS not in sys.path:
    sys.path.append(TOOLS)
import traci
import sumolib

DELAY_MS = 500
STEP_LENGTH = 0.5
MAX_SIM_STEPS = 1200
RANDOM_SEED = 42
random.seed(RANDOM_SEED)

STATIONS = {
    "ambulance0": ("A_B_parking", "A_B"),
    "ambulance1": ("D_G_parking", "D_G"),
    "ambulance2": ("H_I_parking", "H_I"),
}
NODE_TO_EDGE = {
    "A": "A_B", "B": "B_C", "C": "C_F",
    "D": "D_E", "E": "E_F", "F": "F_I",
    "G": "G_H", "H": "H_I", "I": "I_H",
}


def build_network():
    netfile = BASE / "demo.net.xml"
    subprocess.run([sumolib.checkBinary("netconvert"), "-n", "nodes.xml", "-e", "edges.xml", "-o", str(netfile)], check=True)
    return sumolib.net.readNet(str(netfile))


def dijkstra(net, start_edge, target_edge, start_pos=0.0, target_pos=None):
    """Shortest legal directed road path weighted by metres."""
    if start_edge.startswith(":") or target_edge.startswith(":"):
        return None
    try:
        start = net.getEdge(start_edge)
        target = net.getEdge(target_edge)
    except Exception:
        return None
    target_len = target.getLength() if target_pos is None else max(0.0, target_pos)
    if start_edge == target_edge:
        if target_len >= start_pos:
            return [start_edge], target_len - start_pos
        return None
    queue = [(max(0.0, start.getLength() - start_pos), start_edge, [start_edge])]
    best = {}
    while queue:
        dist, eid, path = heapq.heappop(queue)
        if eid == target_edge:
            return path, dist - (net.getEdge(target_edge).getLength() - target_len)
        if dist >= best.get(eid, float("inf")):
            continue
        best[eid] = dist
        for nxt, connections in net.getEdge(eid).getOutgoing().items():
            if not any(c.getToLane().allows("emergency") for c in connections):
                continue
            nid = nxt.getID()
            if nid.startswith(":"):
                continue
            heapq.heappush(queue, (dist + nxt.getLength(), nid, path + [nid]))
    return None


def main():
    print("\n=== EMERGENCY V2X ROUTE OPTIMIZATION ===")
    print(f"SUMO GUI delay: {DELAY_MS} ms | step length: {STEP_LENGTH} s")
    print("1. Accident emergency (repeatable simulated accident)")
    print("2. Manual ambulance emergency (choose ambulance and destination node)")
    choice = input("Select mode (1 or 2): ").strip()
    if choice not in ("1", "2"):
        print("Please choose 1 or 2.")
        return

    net = build_network()
    sumo = sumolib.checkBinary("sumo-gui")
    cmd = [sumo, "-n", "demo.net.xml", "--step-length", str(STEP_LENGTH),
           "--delay", str(DELAY_MS), "--start", "--collision.action", "warn",
           "--collision.check-junctions", "true", "--time-to-teleport", "-1",
           "--seed", str(RANDOM_SEED), "--quit-on-end", "false"]
    traci.start(cmd)
    V = traci.vehicle
    active_ambulance = None
    target_edge = None
    target_pos = None
    incident_time = None
    planned_distance = 0.0
    planned_route = []
    arrived = False
    yielding = {}
    start_distance = 0.0

    def add_vehicle(vid, route, vtype, lane="best", pos="base"):
        rid = "route_" + vid
        if rid not in traci.route.getIDList():
            traci.route.add(rid, route)
        V.add(vid, rid, typeID=vtype, depart="now", departLane=str(lane), departPos=str(pos), departSpeed="max")

    try:
        # Define local vehicle types; all settings are simulation-only.
        V_TYPE = traci.vehicletype
        V_TYPE.copy("DEFAULT_VEHTYPE", "car")
        V_TYPE.setVehicleClass("car", "passenger")
        V_TYPE.setMaxSpeed("car", 9.0)
        V_TYPE.copy("DEFAULT_VEHTYPE", "ambulance")
        V_TYPE.setVehicleClass("ambulance", "emergency")
        V_TYPE.setShapeClass("ambulance", "emergency")
        V_TYPE.setMaxSpeed("ambulance", 13.89)

        for amb, (parking_edge, _) in STATIONS.items():
            add_vehicle(amb, [parking_edge], "ambulance", lane=0, pos=8)
            V.setColor(amb, (245, 245, 245, 255))
            # Keep the ambulance at its station without creating a SUMO stop.
            # A long-duration stop can fail to resume if the vehicle has not
            # reached the stop position when an emergency is dispatched.
            V.setSpeed(amb, 0)

        # Seed ordinary traffic along connected routes in the supplied grid.
        traffic_routes = [
            ["A_B", "B_E", "E_F", "F_I"], ["D_E", "E_F", "F_I"],
            ["H_E", "E_F", "F_I"], ["G_H", "H_I"],
            ["C_B", "B_A"], ["I_F", "F_E", "E_D"],
        ]
        for i, route in enumerate(traffic_routes):
            try:
                add_vehicle(f"traffic{i}", route, "car", lane=i % 2, pos=8 + (i % 3) * 5)
                V.setColor(f"traffic{i}", (235, 190, 35, 255))
            except traci.TraCIException as exc:
                print(f"[TRAFFIC] Could not add traffic{i}: {exc}")

        if choice == "1":
            # Reproducible accident trigger: two vehicles are stopped at a marked incident point.
            target_edge = "E_F"
            target_pos = net.getEdge(target_edge).getLength() * 0.72
            add_vehicle("crash_car_1", [target_edge], "car", lane=0, pos=max(5, target_pos-8))
            add_vehicle("crash_car_2", [target_edge], "car", lane=0, pos=max(2, target_pos-18))
            for crash_id in ("crash_car_1", "crash_car_2"):
                V.setSpeed(crash_id, 0)
                V.setColor(crash_id, (230, 35, 35, 255))
            print("[INFO] Demonstration accident vehicles placed on E_F. This is a repeatable simulated incident, not a physical crash.")
            incident_time = traci.simulation.getTime()
        else:
            print("Available ambulance IDs:", ", ".join(STATIONS))
            amb = input("Enter ambulance ID (ambulance0/1/2): ").strip()
            if amb not in STATIONS:
                print("Unknown ambulance ID.")
                return
            node = input("Enter destination node (A, B, C, D, E, F, G, H, I): ").strip().upper()
            if node not in NODE_TO_EDGE:
                print("Unknown destination node.")
                return
            active_ambulance = amb
            target_edge = NODE_TO_EDGE[node]
            target_pos = net.getEdge(target_edge).getLength() * 0.85
            incident_time = traci.simulation.getTime()
            result = dijkstra(net, STATIONS[amb][1], target_edge, 0, target_pos)
            if not result:
                raise RuntimeError("No legal route found to the selected destination.")
            planned_route, planned_distance = result
            V.setRoute(amb, [STATIONS[amb][0]] + planned_route)
            V.setColor(amb, (0, 110, 255, 255))
            # -1 releases the station speed hold and restores SUMO speed control.
            V.setSpeed(amb, -1)
            print(f"[AMBULANCE RELEASED] {amb} leaving station for node {node}")
            start_distance = V.getDistance(amb)
            print(f"[MANUAL EMERGENCY] {amb} -> node {node}")
            print(f"[DIJKSTRA] Route: {' -> '.join(planned_route)} | distance: {planned_distance:.1f} m")

        for step in range(MAX_SIM_STEPS):
            traci.simulationStep()
            now = traci.simulation.getTime()
            ids = set(V.getIDList())

            # Automatic dispatch in accident mode. Also listens for actual SUMO collision events.
            if choice == "1" and active_ambulance is None:
                collision_events = traci.simulation.getCollisions()
                real_pair = None
                for col in collision_events:
                    pair = [col.collider, col.victim]
                    if all(x in ids and not x.startswith("ambulance") for x in pair):
                        real_pair = pair
                        break
                # The preset red incident is the repeatable default demo trigger.
                if real_pair or ("crash_car_1" in ids and "crash_car_2" in ids):
                    if real_pair:
                        source = real_pair[0]
                        target_edge = V.getRoadID(source)
                        target_pos = V.getLanePosition(source)
                        print(f"[COLLISION DETECTED] {real_pair} on {target_edge}")
                    else:
                        print("[ACCIDENT DETECTED] Repeatable simulated accident on E_F")
                    for cid in (real_pair or ["crash_car_1", "crash_car_2"]):
                        if cid in ids:
                            V.setSpeed(cid, 0)
                            V.setColor(cid, (230, 35, 35, 255))
                    candidates = []
                    for aid, (_, approach_edge) in STATIONS.items():
                        if aid not in ids:
                            continue
                        result = dijkstra(net, approach_edge, target_edge, 0, target_pos)
                        if result:
                            route, dist = result
                            candidates.append((dist, aid, route))
                    if not candidates:
                        raise RuntimeError("No available ambulance has a legal route to the incident.")
                    planned_distance, active_ambulance, planned_route = min(candidates)
                    # Ambulances are held at stations with setSpeed(0), not a
                    # long-duration stop. Resetting to -1 reliably releases them.
                    V.setRoute(active_ambulance, [STATIONS[active_ambulance][0]] + planned_route)
                    V.setColor(active_ambulance, (0, 110, 255, 255))
                    V.setSpeed(active_ambulance, -1)
                    print(f"[AMBULANCE RELEASED] {active_ambulance} dispatched to incident")
                    incident_time = now
                    start_distance = V.getDistance(active_ambulance)
                    print(f"[DISPATCH] Selected {active_ambulance}; Dijkstra distance {planned_distance:.1f} m")
                    print("[V2I] Incident notification sent to simulated roadside/CEN layer")
                    print("[V2V] Emergency warning broadcast to nearby traffic")
                    try:
                        traci.gui.trackVehicle("View #0", active_ambulance)
                    except traci.TraCIException:
                        pass

            if active_ambulance and active_ambulance in ids:
                edge = V.getRoadID(active_ambulance)
                pos = V.getLanePosition(active_ambulance)
                # Yielding: vehicles on the ambulance's upcoming route move to lane 0 if safely possible.
                requested = set()
                # Detect arrival after the ambulance reaches/passes the target
                # position on the destination edge; exact-position matching can
                # be skipped between 0.5-second simulation steps.
                if edge == target_edge and pos >= max(0.0, target_pos - 8.0):
                    arrived = True
                    V.setSpeed(active_ambulance, 0)
                    V.setColor(active_ambulance, (0, 210, 60, 255))
                    elapsed = now - incident_time
                    actual = max(0.0, V.getDistance(active_ambulance) - start_distance)
                    print(f"[ARRIVED] {active_ambulance} reached target in {elapsed:.1f}s; travelled {actual:.1f}m")
                    break
                route_now = V.getRoute(active_ambulance)
                idx = max(0, V.getRouteIndex(active_ambulance))
                next_edges = set(route_now[idx:idx+3])
                amb_pos = V.getPosition(active_ambulance)
                if choice == "1" or choice == "2":
                    for vid in ids:
                        if vid == active_ambulance or vid.startswith("ambulance") or vid.startswith("crash_car"):
                            continue
                        try:
                            if V.getRoadID(vid) not in next_edges:
                                continue
                            if math.dist(amb_pos, V.getPosition(vid)) > 90:
                                continue
                            requested.add(vid)
                            if vid not in yielding:
                                yielding[vid] = V.getColor(vid)
                                V.setColor(vid, (255, 205, 0, 255))
                                print(f"[V2V GIVE WAY] {vid} received warning for {active_ambulance}")
                            # Request a lane change to lane 0; SUMO safety checks remain enabled.
                            if V.getLaneIndex(vid) != 0 and not V.getRoadID(vid).startswith(":"):
                                # Lane 0 is the rightmost lane in this SUMO network.
                                # Ask ordinary traffic to move right and leave the
                                # adjacent lane available for the emergency vehicle.
                                V.changeLane(vid, 0, 6)
                            V.setSpeed(vid, min(V.getSpeed(vid), 2.5))
                        except traci.TraCIException:
                            pass
                    for vid in list(yielding):
                        if vid not in requested:
                            old_color = yielding.pop(vid)
                            if vid in ids:
                                V.setColor(vid, old_color)
                                V.setSpeed(vid, -1)
                # Use the rightmost lane as the passing lane where the edge has multiple lanes.
                try:
                    if not edge.startswith(":") and traci.edge.getLaneNumber(edge) > 1:
                        V.changeLane(active_ambulance, 1, 5)
                except traci.TraCIException:
                    pass
            time.sleep(0.03)

        mode = "accident" if choice == "1" else "manual"
        with open(BASE / f"results_{mode}.csv", "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(["mode", "ambulance", "arrived", "planned_route_distance_m", "response_time_s", "route"])
            elapsed = (traci.simulation.getTime()-incident_time) if incident_time is not None else ""
            w.writerow([mode, active_ambulance, arrived, round(planned_distance, 2), round(elapsed, 2) if elapsed != "" else "", " ".join(planned_route)])
        print(f"[SUMMARY] mode={mode}; arrived={arrived}; results_{mode}.csv saved")
        if not arrived:
            print("[NOTE] Destination was not reached within the simulation limit. Inspect traffic/network constraints; do not report this run as successful.")
        input("Press Enter to close SUMO...")
    except KeyboardInterrupt:
        print("Simulation stopped by user.")
    finally:
        try:
            traci.close(False)
        except Exception:
            pass

if __name__ == "__main__":
    main()