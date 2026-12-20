"""Feed synthetic telemetry through rclpy and compare actuator messages on loopback."""
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import time

DIR = [1,1,-1,1, 1,-1,1,-1, -1,1,-1,1, -1,-1,1,-1]
OFFSET = [math.radians(v) for v in (-35,-145,156,0, 35,-145,156,0,
                                     -35,145,-156,0, 35,145,-156,0)]
HOME = [.05,-.35,.65,0, -.05,-.35,.65,0, .05,.35,-.65,0, -.05,.35,-.65,0]
CASES = [(0.,0.,0.),(.05,0.,0.),(0.,.05,0.),(0.,0.,.05),
         (-.05,0.,0.),(.05,.05,0.),(.35,0.,0.)]


def check_output(rows, msg):
    if len(rows) != 16 or len(msg.data.joints_data) != 16:
        raise ValueError("expected 16 rows")
    largest = 0.
    for i,(row,joint) in enumerate(zip(rows,msg.data.joints_data)):
        kp, pos, kd, vel, tau = row
        if joint.control_word != 4:
            raise ValueError(f"unexpected control word at {i}")
        if kp != (0 if i % 4 == 3 else 80) or abs(kd-(.8 if i % 4 == 3 else 2)) > 1e-6:
            raise ValueError(f"unexpected policy gains at {i}")
        # Decode the message independently in the same coordinate system as
        # the controller. Do not compare two copies of its serialized bytes.
        fields = [joint.kp, joint.position*DIR[i]+OFFSET[i], joint.kd,
                  joint.velocity*DIR[i], joint.torque*DIR[i]]
        for j,(got, expected) in enumerate(zip(fields,row)):
            error = abs(got-expected)
            if not math.isfinite(error) or error > 2e-6:
                raise ValueError(f"joint {i}, column {j}: {got} vs {expected}")
            largest = max(largest,error)
    return largest


def loopback(exe, model, tmp):
    import rclpy
    from drdds.msg import JointsData, JointsDataCmd, ImuData, Steer, BatteryData, BatteryDataValue
    from std_msgs.msg import String

    rclpy.init(args=[])
    node = rclpy.create_node("s10_test_fixture")
    inputs = {topic: node.create_publisher(typ, "/fixture/"+topic, 10)
              for topic,typ in [("joints",JointsData),("imu",ImuData),("steer",Steer),
                                ("battery",BatteryData),("button",String)]}
    actual = []
    sub = node.create_subscription(JointsDataCmd,"/fixture/output",actual.append,10)
    proc = subprocess.Popen([exe,model],cwd=tmp)
    try:
        largest = 0.
        for k,axes in enumerate(CASES):
            deadline = time.monotonic()+35
            imu, js, steer = ImuData(), JointsData(), Steer()
            imu.header.stamp.sec = js.header.stamp.sec = k+1
            imu.data.roll, imu.data.pitch, imu.data.yaw = .05,-.06,.12
            imu.data.acc_z, imu.data.omega_z = 9.81, .003
            steer.data.x,steer.data.y,steer.data.yaw = axes
            battery = BatteryData(data=[BatteryDataValue(battery_level=80+k)])
            for i,j in enumerate(js.data.joints_data):
                j.position = (HOME[i]+.0001*(i+1)-OFFSET[i])*DIR[i]
                j.velocity = .001*(i+1)*DIR[i]
                j.torque = -.01*(i+1)*DIR[i]
                j.motion_temp, j.driver_temp, j.status_word = float(31+i),float(24+i),120+i
            frames = dict(joints=js,imu=imu,steer=steer,battery=battery,button=String(data="G20_KEY_L1"))
            req, matrix, ack = [tmp/f"{k}.{s}" for s in ("request","matrix","ok")]
            last_error = "no output received"
            last_sent = 0.
            rows = None
            while time.monotonic() < deadline:
                if proc.poll() is not None:
                    raise RuntimeError(f"fixture exited early with {proc.returncode} in case {k}")
                if req.exists() and not matrix.exists() and time.monotonic()-last_sent > .04:
                    for topic,frame in frames.items():
                        inputs[topic].publish(frame)
                    last_sent = time.monotonic()
                if rows is None and matrix.exists():
                    rows = [list(map(float,line.split())) for line in matrix.read_text().splitlines()]
                    actual.clear()
                rclpy.spin_once(node, timeout_sec=.01)
                if rows is not None and actual:
                    try:
                        delta = check_output(rows,actual[-1])
                    except ValueError as exc:
                        # A previous command can be in flight when the case changes.
                        last_error = str(exc)
                        actual.clear()
                        continue
                    largest = max(largest,delta)
                    ack.touch()
                    print(f"case {k}, axes {axes}, 16 joints, max absolute error {delta:.3g}",flush=True)
                    break
            else:
                raise RuntimeError(f"timeout on case {k}: {last_error}")
        if proc.wait(timeout=8) != 0:
            raise RuntimeError("fixture shutdown failed")
        print(f"PASS: {len(CASES)*182} inference ticks, {len(CASES)*80} output fields, "
              f"{len(CASES)*16} control words. Peak absolute error {largest:.3g}.")
    finally:
        if proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=3)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
        node.destroy_subscription(sub)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    if not Path("/.dockerenv").exists() or {p.name for p in Path("/sys/class/net").iterdir()} != {"lo"}:
        raise SystemExit("Run this test inside Docker with --network none")
    with tempfile.TemporaryDirectory() as work:
        loopback(Path(sys.argv[1]).resolve(strict=True),Path(sys.argv[2]).resolve(strict=True),Path(work))
