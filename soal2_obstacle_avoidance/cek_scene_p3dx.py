import numpy as np
from coppeliasim_zmqremoteapi_client import RemoteAPIClient

client = RemoteAPIClient("localhost", 23000)
sim = client.require("sim")

all_handles = sim.getObjectsInTree(sim.handle_scene, sim.handle_all, 0)
print(f"Total objek di scene: {len(all_handles)}")
for h in all_handles:
    alias = sim.getObjectAlias(h, 1)
    obj_type = sim.getObjectType(h)
    pos = np.round(sim.getObjectPosition(h, -1), 4)
    print(f"Handle: {h:3d} | Type: {obj_type:2d} | Alias: {alias:35s} | Pos: {pos}")