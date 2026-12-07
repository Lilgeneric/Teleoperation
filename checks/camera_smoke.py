"""Bounded real-camera/ROS/recorder integration check. No CAN or Quest command node."""
import json
import os
from pathlib import Path
import signal
import subprocess
import time

root=Path(__file__).resolve().parents[1]
cameras=json.loads((root/'config/cameras.json').read_text())
processes=[]
logs=[]
try:
    log=(root/'reports/ros_camera_test_capture.log').open('w');logs.append(log)
    processes.append(subprocess.Popen(['ros2','run','oculus_reader','rgb_cameras.py'],
        stdout=log,stderr=subprocess.STDOUT,start_new_session=True))
    log=(root/'reports/ros_camera_test_recorder.log').open('w');logs.append(log)
    processes.append(subprocess.Popen(['ros2','run','oculus_reader','dryrun_recorder.py'],
                    stdout=log,stderr=subprocess.STDOUT,start_new_session=True))
    deadline=time.monotonic()+30
    ready=False
    while time.monotonic()<deadline:
        capture_log=root/'reports/ros_camera_test_capture.log'
        if capture_log.exists() and 'RGB sources:' in capture_log.read_text():
            ready=True
            break
        if processes[0].poll() is not None:
            break
        time.sleep(0.1)
    if ready:
        time.sleep(10)
finally:
    for process in processes:
        if process.poll() is None:os.killpg(process.pid,signal.SIGINT)
    for process in processes:
        try:process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid,signal.SIGTERM);process.wait(timeout=3)
    for log in logs:log.close()
log=(root/'reports/ros_camera_test_recorder.log').read_text()
line=next(line for line in log.splitlines() if 'Dry-run data: ' in line)
folder=Path(line.split('Dry-run data: ',1)[1])
manifest=json.loads((folder/'manifest.json').read_text())
result={'episode':str(folder),'counts':manifest.get('image_counts',{}),
        'RMW':os.environ.get('RMW_IMPLEMENTATION','default'),
        'exit_codes':[p.returncode for p in processes]}
result['passed']=all(result['counts'].get(c['name'],0)>10 for c in cameras) and all(c==0 for c in result['exit_codes'])
(root/'reports/camera_ros_smoke.json').write_text(json.dumps(result,indent=2)+'\n')
print(json.dumps(result,indent=2))
raise SystemExit(0 if result['passed'] else 1)
