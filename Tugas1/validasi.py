
from coppeliasim_zmqremoteapi_client import RemoteAPIClient
import math
import csv

client = RemoteAPIClient()
sim = client.require('sim')

joint_paths = [
    '/Dobot/motor1',
    '/Dobot/motor2',
    '/Dobot/motor3',
    '/Dobot/motor4'
]

joints = [sim.getObject(path) for path in joint_paths]
suction = sim.getObject('/Dobot/suctionCup')

test_poses = [
    [0, 20, 0, 0],
    [50, 20, 0, 0],
    [50, 45, 62, 0],
    [60, 60, 40, 0],
    [80, 50, 50, 0],
    [10, 60, -10, 0]
]

rows = []

for index, pose in enumerate(test_poses, start=1):
    for handle, angle_deg in zip(joints, pose):
        sim.setJointTargetPosition(handle, math.radians(angle_deg))

    # Beri waktu agar joint mencapai target.
    # Jalankan simulasi dalam kondisi aman dan periksa gerak robot.
    for _ in range(100):
        sim.step()

    actual_angles = [
        math.degrees(sim.getJointPosition(handle))
        for handle in joints
    ]

    xyz = sim.getObjectPosition(suction, sim.handle_world)

    rows.append([
        index, *pose, *actual_angles, *xyz
    ])

with open('dobot_fk_validation.csv', 'w',
          newline='', encoding='utf-8-sig') as f:
    writer = csv.writer(f)
    writer.writerow([
        'test_id',
        'q1_command','q2_command','q3_command','q4_command',
        'q1_actual','q2_actual','q3_actual','q4_actual',
        'x_world','y_world','z_world'
    ])
    writer.writerows(rows)

print('Hasil tersimpan: dobot_fk_validation.csv')
