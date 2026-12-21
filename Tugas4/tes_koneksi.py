
from coppeliasim_zmqremoteapi_client import RemoteAPIClient

client = RemoteAPIClient()
sim = client.require("sim")

print("\n===== DAFTAR OBJEK COPPELIASIM =====")

objects = sim.getObjectsInTree(
    sim.handle_scene,
    sim.handle_all,
    0
)

for obj in objects:
    try:
        nama = sim.getObjectAlias(obj)
        tipe = sim.getObjectType(obj)

        print(f"Nama: {nama} | Handle: {obj} | Tipe: {tipe}")

    except Exception as e:
        print("Gagal membaca objek:", e)

print("\n===== SELESAI =====")
