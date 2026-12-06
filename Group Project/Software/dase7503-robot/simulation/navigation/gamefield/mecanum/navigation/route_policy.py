"""Choose Nav2 goals; near racks need no mandatory central detour."""
def transport_waypoints(letter, robot_x, destination, strategy='optimized'):
    if strategy == 'optimized':
        # Keep the coarse global goal clear of the west wall for the circular
        # planning envelope. Precision docking performs the final 3 cm.
        return [(destination[0]+.03,destination[1])]
    points=[]
    if robot_x >= .95:
        points.append((robot_x,1.05))
    points.extend([(.95,1.0),tuple(destination)])
    return points
