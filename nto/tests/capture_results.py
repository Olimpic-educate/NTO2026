#!/usr/bin/env python3
"""Save the current latched /insulators JSON for offline evaluation."""
import argparse, json
from pathlib import Path
import rospy
from std_msgs.msg import String
ap=argparse.ArgumentParser(); ap.add_argument('output',type=Path); a=ap.parse_args(rospy.myargv()[1:]); rospy.init_node('capture_insulators',anonymous=True); msg=rospy.wait_for_message('/insulators',String,timeout=10); a.output.write_text(json.dumps(json.loads(msg.data),ensure_ascii=False,indent=2),encoding='utf-8')
