"""Feed the obstacles node synthetic gap points (what rb5-ground-navigation/pcd_wrapper would publish
from the RealSense point cloud) and check the motor commands it emits on /ground_based/cmd."""
import time, rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point, Pose
from std_msgs.msg import Float32, Int8MultiArray

# header constants (include/obstacles.hpp)
FOV_X, INIT_V, TRX, TRY, MIN_TR, MAX_TR, MIN_Z = .55, 63, .85, .85, 41, 63, .4

def expected(p1x, p2x, minz):
    mid = (p1x + p2x) / 2
    x = int((-100 / FOV_X) * mid * TRX); y = INIT_V
    if x != 0:
        y = int(y * TRY)
        if abs(x) < MIN_TR: x = MIN_TR * (1 if x > 0 else -1)
        elif abs(x) > MAX_TR: x = MAX_TR * (1 if x > 0 else -1)
    if minz < MIN_Z: x, y = 0, 0
    return x, y

SCEN = [  # name, ld_point1.x, ld_point2.x, min_z
    ("gap straight ahead", -0.30, 0.30, 1.5),
    ("gap to the right",    0.10, 0.50, 1.5),
    ("gap to the left",    -0.50, -0.10, 1.5),
    ("small offset left",  -0.20, 0.10, 1.5),
    ("obstacle too close", -0.30, 0.30, 0.25),
]

class Driver(Node):
    def __init__(self):
        super().__init__('obstacles_driver')
        self.p1 = self.create_publisher(Point, '/pointcloud_depth_wrapper/ld_point1', 10)
        self.p2 = self.create_publisher(Point, '/pointcloud_depth_wrapper/ld_point2', 10)
        self.pz = self.create_publisher(Float32, '/pointcloud_depth_wrapper/min_z', 10)
        self.pp = self.create_publisher(Pose, '/orb_slam3_ros_wrapper/pose', 10)
        self.cmds = []
        self.create_subscription(Int8MultiArray, '/ground_based/cmd', lambda m: self.cmds.append(tuple(m.data)), 10)

def main():
    rclpy.init(); n = Driver(); ok = True
    t0 = time.time()
    while time.time() - t0 < 3: rclpy.spin_once(n, timeout_sec=0.1)   # discovery
    for name, a, b, z in SCEN:
        n.cmds.clear(); t0 = time.time(); k = 0
        while time.time() - t0 < 3.0:
            n.p1.publish(Point(x=a, y=0.0, z=1.0)); n.p2.publish(Point(x=b, y=0.0, z=1.0))
            n.pz.publish(Float32(data=z))
            ps = Pose(); ps.position.x = 0.01 * k; n.pp.publish(ps); k += 1
            rclpy.spin_once(n, timeout_sec=0.1)
        exp = expected(a, b, z)
        got = n.cmds[-1] if n.cmds else None
        good = got is not None and tuple(got[-2:]) == exp
        ok &= good
        print(f"[demo]   {name:20s} ld_x=({a:+.2f},{b:+.2f}) min_z={z:.2f} -> cmd {got} expected {exp} "
              f"({len(n.cmds)} msgs) {'OK' if good else 'MISMATCH'}")
    print(f"[demo] Part B {'PASS' if ok else 'FAIL'}")
    n.destroy_node(); rclpy.shutdown()
    return 0 if ok else 1

if __name__ == '__main__':
    raise SystemExit(main())
