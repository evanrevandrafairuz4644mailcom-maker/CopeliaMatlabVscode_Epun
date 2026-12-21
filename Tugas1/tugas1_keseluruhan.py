
from coppeliasim_zmqremoteapi_client import RemoteAPIClient
import time
import signal
import csv
import os
from datetime import datetime

# =========================================================
# DOBOT PICK AND PLACE - 30 SPAWNING x 3 CUBOID
# TANPA JEDA BUATAN ANTAR GERAKAN
# =========================================================

TOTAL_SPAWN_ROUNDS = 30
CUBOIDS_PER_BATCH = 3
TOTAL_BATCHES = TOTAL_SPAWN_ROUNDS + 1
TOTAL_CYCLES = TOTAL_BATCHES * CUBOIDS_PER_BATCH

CONVEYOR_SPEED = 0.15
CONVEYOR_DIRECTION = -1
CONVEYOR_RUN_TIME = 3.0

MOVEMENT_TIMEOUT = 30.0
POLL_INTERVAL = 0.01

HOME = (0, 0, 0, 0)

APPROACH_POSITIONS = {
    1: (50, 20, 0, 0),
    2: (60, 60, 0, 0),
    3: (80, 40, 0, 0),
}

PICK_POSITIONS = {
    1: (50, 45, 62, 0),
    2: (60, 60, 40, 0),
    3: (80, 50, 50, 0),
}

CONVEYOR_APPROACH = (10, 50, -20, 0)
CONVEYOR_POSITION = (10, 60, -10, 0)

CUBOID_PATHS = [
    "/Cuboid[0]",
    "/Cuboid[1]",
    "/Cuboid[2]"
]

client = None
sim = None
stop_requested = False
cuboid_templates = []
log_rows = []

# =========================================================
# LOGGING
# =========================================================

LOG_DIR = "logs"
os.makedirs(LOG_DIR, exist_ok=True)

timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
LOG_FILE = os.path.join(
    LOG_DIR,
    f"soal1_30_spawning_fast_{timestamp}.csv"
)


CSV_COLUMNS = [
    "batch", "cycle", "cuboid", "status",
    "duration_sec", "start_time", "end_time", "error"
]

# Buat file CSV dan header SEJAK PROGRAM DIMULAI.
# Gunakan path absolut agar lokasi file mudah ditemukan.
LOG_FILE = os.path.abspath(LOG_FILE)

def initialize_log():
    with open(LOG_FILE, "w", newline="", encoding="utf-8-sig") as f:
        writer = csv.DictWriter(f, fieldnames=CSV_COLUMNS)
        writer.writeheader()
        f.flush()
        os.fsync(f.fileno())
    print(f"[CSV CREATED] {LOG_FILE}")

def append_log(row):
    # Tambahkan satu baris setiap satu cuboid selesai/gagal.
    with open(LOG_FILE, "a", newline="", encoding="utf-8-sig") as f:
        writer = csv.DictWriter(f, fieldnames=CSV_COLUMNS)
        writer.writerow(row)
        f.flush()
        os.fsync(f.fileno())
    log_rows.append(row)
    print(f"[CSV SAVED] Siklus {row['cycle']} | {row['status']} | {LOG_FILE}")

def save_log():
    # Tidak menulis ulang file; setiap baris sudah disimpan langsung.
    print(f"[CSV LOCATION] {LOG_FILE}")


# =========================================================
# STOP CONTROL
# =========================================================

def handle_ctrl_c(signum, frame):
    global stop_requested
    stop_requested = True
    print("\n[STOP] Permintaan berhenti diterima.")


signal.signal(signal.SIGINT, handle_ctrl_c)


def check_stop():
    if stop_requested:
        raise KeyboardInterrupt


# =========================================================
# INITIAL CUBOID TEMPLATE
# =========================================================

def capture_initial_cuboids():
    global cuboid_templates

    cuboid_templates = []

    for path in CUBOID_PATHS:
        handle = sim.getObject(path)

        position = sim.getObjectPosition(
            handle, sim.handle_world
        )

        orientation = sim.getObjectOrientation(
            handle, sim.handle_world
        )

        cuboid_templates.append({
            "handle": handle,
            "position": position,
            "orientation": orientation
        })

        print(f"[TEMPLATE] {path}: {position}")

    if len(cuboid_templates) != 3:
        raise RuntimeError("Tiga cuboid awal tidak ditemukan.")

    print("[OK] Template tiga cuboid tersimpan.")


# =========================================================
# SPAWNING
# =========================================================

def spawn_new_batch(batch_number):
    check_stop()

    print(f"\n[SPAWNING] Batch {batch_number}/{TOTAL_BATCHES}")

    source_handles = [
        item["handle"] for item in cuboid_templates
    ]

    new_handles = sim.copyPasteObjects(source_handles, 0)

    if not new_handles or len(new_handles) != 3:
        raise RuntimeError(
            f"Spawn gagal. Jumlah objek: "
            f"{0 if not new_handles else len(new_handles)}"
        )

    for i, new_handle in enumerate(new_handles):
        check_stop()

        template = cuboid_templates[i]

        sim.setObjectPosition(
            new_handle,
            sim.handle_world,
            template["position"]
        )

        sim.setObjectOrientation(
            new_handle,
            sim.handle_world,
            template["orientation"]
        )

        try:
            sim.resetDynamicObject(new_handle)
        except Exception:
            pass

        print(f"[SPAWN OK] Cuboid {i + 1}, handle {new_handle}")

    print("[SPAWN COMPLETE] Tiga cuboid siap diproses.")


# =========================================================
# CONVEYOR
# =========================================================

def conveyor_start():
    check_stop()

    sim.setFloatSignal("conveyor_speed", CONVEYOR_SPEED)
    sim.setInt32Signal("conveyor_direction", CONVEYOR_DIRECTION)
    sim.setInt32Signal("conveyor_start", 1)

    print("[CONVEYOR] ON")


def conveyor_stop():
    if sim is not None:
        try:
            sim.setInt32Signal("conveyor_start", 0)
            print("[CONVEYOR] OFF")
        except Exception as error:
            print("[WARNING] Conveyor:", error)


def run_conveyor():
    conveyor_start()

    deadline = time.monotonic() + CONVEYOR_RUN_TIME

    try:
        while time.monotonic() < deadline:
            check_stop()
            # Tidak ada time.sleep().
            # Conveyor tetap berjalan selama durasi yang ditentukan.
    finally:
        conveyor_stop()


# =========================================================
# DOBOT COMMAND
# =========================================================

def send_command(angles, suction):
    check_stop()

    sim.setInt32Signal("dobot_done", 0)

    for i, angle in enumerate(angles, start=1):
        sim.setFloatSignal(f"dobot_m{i}", float(angle))

    sim.setInt32Signal(
        "dobot_suction",
        1 if suction else 0
    )

    sim.setInt32Signal("dobot_cmd", 1)

    deadline = time.monotonic() + MOVEMENT_TIMEOUT

    while time.monotonic() < deadline:
        check_stop()

        if sim.getInt32Signal("dobot_done") == 1:
            sim.setInt32Signal("dobot_cmd", 0)
            return True

        # Polling status tanpa jeda buatan.

    sim.setInt32Signal("dobot_cmd", 0)

    raise TimeoutError(f"Movement timeout: {angles}")


def move_robot(description, angles, suction):
    check_stop()

    print(f"\n[MOVE] {description} | Motor: {angles}")

    send_command(angles, suction)

    print(f"[DONE] {description}")


# =========================================================
# PICK AND PLACE
# =========================================================

def pick_and_place(cycle, batch, cuboid_number):
    check_stop()

    approach = APPROACH_POSITIONS[cuboid_number]
    pick = PICK_POSITIONS[cuboid_number]

    print("\n" + "=" * 55)
    print(f"BATCH {batch}/{TOTAL_BATCHES}")
    print(f"CYCLE {cycle}/{TOTAL_CYCLES}")
    print(f"CUBOID {cuboid_number}/3")
    print("=" * 55)

    # 1. Approach cuboid
    move_robot("Approach cuboid", approach, False)

    # 2. Turun ke posisi pick
    move_robot("Pick position", pick, False)

    # 3. Aktifkan suction
    move_robot("Suction ON", pick, True)

    # 4. Angkat cuboid
    move_robot("Lift cuboid", approach, True)

    # 5. Menuju conveyor
    move_robot("Approach conveyor", CONVEYOR_APPROACH, True)

    # 6. Turun ke conveyor
    move_robot("Release position", CONVEYOR_POSITION, True)

    # 7. Lepaskan cuboid
    move_robot("Suction OFF", CONVEYOR_POSITION, False)

    # 8. Menjauh dari conveyor
    move_robot("Retreat conveyor", CONVEYOR_APPROACH, False)

    # 9. Jalankan conveyor
    run_conveyor()

    # 10. Kembali HOME
    move_robot("Return HOME", HOME, False)

    print(f"[CYCLE COMPLETE] {cycle}/{TOTAL_CYCLES}")


# =========================================================
# SUMMARY
# =========================================================

def show_summary():
    success = sum(
        row["status"] == "SUCCESS" for row in log_rows
    )

    failed = sum(
        row["status"] == "FAILED" for row in log_rows
    )

    durations = [
        row["duration_sec"]
        for row in log_rows
        if row["status"] == "SUCCESS"
    ]

    print("\n" + "=" * 55)
    print("HASIL PENGUJIAN")
    print("=" * 55)
    print("Target spawning :", TOTAL_SPAWN_ROUNDS)
    print("Batch termasuk awal:", TOTAL_BATCHES)
    print("Target cuboid    :", TOTAL_CYCLES)
    print("Tercatat         :", len(log_rows))
    print("Berhasil         :", success)
    print("Gagal            :", failed)

    if log_rows:
        print(
            "Completion rate  : "
            f"{success / len(log_rows) * 100:.2f}%"
        )

    if durations:
        print(
            f"Rata-rata siklus : "
            f"{sum(durations) / len(durations):.3f} detik"
        )

    print("=" * 55)


# =========================================================
# MAIN
# =========================================================

try:
    print("=" * 60)
    print("DOBOT PICK AND PLACE - 30 SPAWNING")
    print("=" * 60)

    initialize_log()
    print("[INFO] CSV akan diisi otomatis setiap satu cuboid selesai diproses.")

    client = RemoteAPIClient()
    sim = client.require("sim")

    print("[OK] Connected to CoppeliaSim.")

    if sim.getSimulationState() == sim.simulation_stopped:
        sim.startSimulation()

        # Tunggu status simulasi aktif tanpa time.sleep().
        while sim.getSimulationState() == sim.simulation_stopped:
            check_stop()

    capture_initial_cuboids()

    sim.setInt32Signal("dobot_cmd", 0)
    sim.setInt32Signal("dobot_done", 0)
    sim.setInt32Signal("dobot_suction", 0)
    sim.setInt32Signal("conveyor_start", 0)

    check_stop()

    move_robot("Initial HOME", HOME, False)

    global_cycle = 0

    # Batch 1 = cuboid awal.
    # Batch 2 sampai 31 = 30 kali spawning.
    for batch in range(1, TOTAL_BATCHES + 1):
        check_stop()

        print(f"\n[START BATCH] {batch}/{TOTAL_BATCHES}")

        if batch > 1:
            spawn_new_batch(batch)

        for cuboid_number in range(1, 4):
            check_stop()

            global_cycle += 1

            start_time = datetime.now()
            start_clock = time.monotonic()

            status = "INTERRUPTED"
            error_message = ""
            try:
                pick_and_place(
                    global_cycle,
                    batch,
                    cuboid_number
                )
                status = "SUCCESS"

            except KeyboardInterrupt:
                status = "INTERRUPTED"
                error_message = "Dihentikan pengguna (Ctrl+C)"
                raise

            except Exception as error:
                status = "FAILED"
                error_message = str(error)
                conveyor_stop()
                raise

            finally:
                duration = time.monotonic() - start_clock
                end_time = datetime.now()
                row = {
                    "batch": batch,
                    "cycle": global_cycle,
                    "cuboid": cuboid_number,
                    "status": status,
                    "duration_sec": round(duration, 4),
                    "start_time": start_time.isoformat(timespec="seconds"),
                    "end_time": end_time.isoformat(timespec="seconds"),
                    "error": error_message
                }
                append_log(row)

        print(f"[BATCH COMPLETE] {batch}/{TOTAL_BATCHES}")

    print("\n[FINISH] Semua 93 cuboid telah diproses.")

except KeyboardInterrupt:
    print("\n[STOP] Program dihentikan pengguna.")

except Exception as error:
    print("\n[ERROR]", error)

finally:
    conveyor_stop()

    if sim is not None:
        try:
            sim.setInt32Signal("dobot_cmd", 0)
            sim.setInt32Signal("dobot_done", 0)
            sim.setInt32Signal("dobot_suction", 0)
        except Exception as error:
            print("[WARNING] Cleanup:", error)

    save_log()
    show_summary()

    print("[EXIT] Program selesai.")
