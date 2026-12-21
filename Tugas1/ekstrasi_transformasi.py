
from coppeliasim_zmqremoteapi_client import RemoteAPIClient
import json
import math
from datetime import datetime

# ==================================================
# EKSTRAKSI TRANSFORMASI RELATIF DOBOT MAGICIAN
# ==================================================

client = RemoteAPIClient()
sim = client.require("sim")

OUTPUT_FILE = "transformasi_fk.json"

print("=" * 65)
print("EKSTRAKSI TRANSFORMASI FK DOBOT MAGICIAN")
print("=" * 65)

# ==================================================
# FUNGSI PEMBANTU
# ==================================================

def safe_call(function, *args):
    try:
        return function(*args)
    except Exception as error:
        return {
            "error": str(error)
        }


def round_list(values, digits=8):
    if isinstance(values, list):
        return [
            round(v, digits) if isinstance(v, (int, float)) else v
            for v in values
        ]
    return values


def get_joint_axis(matrix):
    """
    Sumbu Z lokal joint dalam koordinat dunia.
    Matriks CoppeliaSim disimpan secara row-major
    dengan translasi pada indeks 3, 7, dan 11.
    """

    return [
        matrix[2],
        matrix[6],
        matrix[10]
    ]


# ==================================================
# OBJEK TARGET
# ==================================================

TARGET_OBJECTS = {
    "motor1": "/Dobot/motor1",
    "motor2": "/Dobot/motor2",
    "motor3": "/Dobot/motor3",
    "motor4": "/Dobot/motor4",
    "auxMotor1": "/Dobot/auxMotor1",
    "auxMotor2": "/Dobot/auxMotor2",
    "auxJoint": "/Dobot/auxJoint",
    "suctionCup": "/Dobot/suctionCup",
}

data = {
    "metadata": {
        "robot": "Dobot Magician",
        "source": "CoppeliaSim",
        "capture_time": datetime.now().isoformat(),
        "units": {
            "position": "meter",
            "angle": "radian",
            "axis": "unit vector"
        }
    },
    "objects": {},
    "relationships": []
}


# ==================================================
# EKSTRAKSI SETIAP OBJEK
# ==================================================

for name, path in TARGET_OBJECTS.items():

    print("\n" + "-" * 65)
    print("OBJECT:", name)
    print("PATH:", path)

    try:
        handle = sim.getObject(path)

        parent = sim.getObjectParent(handle)

        # Transformasi dunia
        matrix_world = sim.getObjectMatrix(
            handle,
            sim.handle_world
        )

        position_world = sim.getObjectPosition(
            handle,
            sim.handle_world
        )

        quaternion_world = sim.getObjectQuaternion(
            handle,
            sim.handle_world
        )

        # Transformasi relatif terhadap parent
        if parent != -1:

            matrix_relative = sim.getObjectMatrix(
                handle,
                parent
            )

            position_relative = sim.getObjectPosition(
                handle,
                parent
            )

        else:
            matrix_relative = matrix_world
            position_relative = position_world

        object_type = sim.getObjectType(handle)

        item = {
            "path": path,
            "handle": handle,
            "parent_handle": parent,
            "object_type": object_type,
            "position_world": round_list(position_world),
            "position_relative": round_list(position_relative),
            "quaternion_world": round_list(quaternion_world),
            "matrix_world": round_list(matrix_world),
            "matrix_relative": round_list(matrix_relative)
        }

        # ==========================================
        # INFORMASI JOINT
        # ==========================================

        if object_type == sim.object_joint_type:

            joint_position = sim.getJointPosition(handle)

            joint_type = safe_call(
                sim.getJointType,
                handle
            )

            joint_interval = safe_call(
                sim.getJointInterval,
                handle
            )

            joint_axis_world = get_joint_axis(
                matrix_world
            )

            item["joint"] = {
                "joint_type": joint_type,
                "position_rad": joint_position,
                "position_deg": math.degrees(joint_position),
                "interval": joint_interval,
                "local_axis": [0, 0, 1],
                "world_axis": round_list(joint_axis_world)
            }

        data["objects"][name] = item

        data["relationships"].append({
            "object": name,
            "parent_handle": parent,
            "relative_position": round_list(position_relative),
            "relative_matrix": round_list(matrix_relative)
        })

        print("Handle:", handle)
        print("Parent:", parent)
        print("Position relative:", round_list(position_relative))
        print("Position world:", round_list(position_world))
        print("Matrix relative:", round_list(matrix_relative))

        if "joint" in item:
            print("Joint angle:", round(item["joint"]["position_deg"], 6))
            print("World axis:", round_list(joint_axis_world))

    except Exception as error:
        print("[ERROR]", name, error)


# ==================================================
# EKSTRAKSI END-EFFECTOR
# ==================================================

try:

    suction = sim.getObject("/Dobot/suctionCup")

    tip_position = sim.getObjectPosition(
        suction,
        sim.handle_world
    )

    tip_matrix = sim.getObjectMatrix(
        suction,
        sim.handle_world
    )

    data["end_effector"] = {
        "path": "/Dobot/suctionCup",
        "position_world": round_list(tip_position),
        "matrix_world": round_list(tip_matrix)
    }

    print("\n" + "=" * 65)
    print("END EFFECTOR")
    print("Position:", round_list(tip_position))
    print("Matrix:", round_list(tip_matrix))

except Exception as error:
    print("[ERROR END EFFECTOR]", error)


# ==================================================
# SIMPAN DATA
# ==================================================

with open(OUTPUT_FILE, "w", encoding="utf-8") as file:

    json.dump(
        data,
        file,
        indent=4,
        ensure_ascii=False
    )

print("\n" + "=" * 65)
print("EKSTRAKSI SELESAI")
print("File:", OUTPUT_FILE)
print("=" * 65) 
