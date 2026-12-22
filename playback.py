"""Arc 6 digital prototype. Use an isolated ROS domain dedicated to simulation."""
import sys, json, time
from pathlib import Path
import rclpy
from sensor_msgs.msg import JointState
rows = json.loads(Path(__file__).with_name('arc-track.json').read_text())
joints = [f'joint{i}' for i in range(1,7)] + ['left_slide','right_slide']

def playback(node):
    publisher = node.create_publisher(JointState,'/joint_states',10)
    begin = time.monotonic()
    def update():
        row = rows[int((time.monotonic()-begin)*50) % (len(rows)-1)]
        sample = JointState()
        sample.header.stamp = node.get_clock().now().to_msg()
        sample.name = joints
        sample.position = row[1:]
        publisher.publish(sample)
    node.create_timer(0.02,update)
    rclpy.spin(node)

def gazebo(node):
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
    from builtin_interfaces.msg import Duration
    pub = node.create_publisher(JointTrajectory,'/joint_trajectory_controller/joint_trajectory',10)
    deadline = time.monotonic()+8
    while pub.get_subscription_count()==0:
        if time.monotonic()>deadline:
            raise RuntimeError('Start Gazebo and check the trajectory controller.')
        rclpy.spin_once(node,timeout_sec=0.1)
    cmd = JointTrajectory()
    cmd.joint_names = joints
    for row in rows[::5]:
        sec, rem = divmod(1000+round(1000*row[0]),1000)
        cmd.points.append(JointTrajectoryPoint(positions=row[1:],
            time_from_start=Duration(sec=sec,nanosec=rem*1000000)))
    pub.publish(cmd)
    time.sleep(1)

if __name__=='__main__':
    rclpy.init(args=[])
    node = rclpy.create_node('arc6_demo')
    try:
        if sys.argv[1:]==['--gazebo']:
            gazebo(node)
        elif len(sys.argv)==1:
            playback(node)
        else:
            raise SystemExit('Use playback.py with no options or with --gazebo')
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
